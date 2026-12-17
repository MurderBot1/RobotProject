#include "rg_audio.h"

#include <windows.h>

#include <audioclient.h>
#include <avrt.h>
#include <mmdeviceapi.h>
#include <mmreg.h>

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "diag.h"
#include "rg_mem.h"

/* WASAPI shared-mode render device. Everything here is main-thread or the one
 * audio thread; the only shared state is a handful of LONG flags and the mixer,
 * which locks its own voice table.
 *
 * The device opens its endpoint on the audio thread, because that thread is the
 * one that renders from it: interface pointers must stay inside the apartment
 * that created them, and the app may have initialised COM as STA on the main
 * thread. That is also why the actual sample rate is only known after the thread
 * has started, and why a device whose mix rate differs from the requested one
 * gets the mixer rebuilt before the first block.
 *
 * avrt.dll is loaded by hand rather than linked: it is a system component that
 * only exists to raise this thread's priority, and a plain link would make the
 * whole platform library depend on the import library being present in every
 * build configuration. */

#define RG_AUDIO_MAX_VOICES 64u
#define RG_AUDIO_DEFAULT_RATE 48000u
#define RG_AUDIO_DEFAULT_FRAMES 480u
#define RG_AUDIO_START_TIMEOUT_MS 4000
#define RG_AUDIO_WAIT_MS 200

typedef HANDLE(WINAPI *rg_av_task_begin)(LPCWSTR, LPDWORD);
typedef BOOL(WINAPI *rg_av_task_end)(HANDLE);
typedef BOOL(WINAPI *rg_av_set_priority)(HANDLE, AVRT_PRIORITY);

/* The system headers only declare these unless a project defines INITGUID in
 * exactly one translation unit. Owning private copies keeps this file linkable
 * whatever the build does. */
static const GUID rg_clsid_mm_enumerator = { 0xbcde0395, 0xe52f, 0x467c,
					     { 0x8e, 0x3d, 0xc4, 0x57, 0x92, 0x91, 0x69, 0x2e } };
static const GUID rg_iid_mm_enumerator = { 0xa95664d2, 0x9614, 0x4f35,
					   { 0xa7, 0x46, 0xde, 0x8d, 0xb6, 0x36, 0x17, 0xe6 } };
static const GUID rg_iid_audio_client = { 0x1cb9ad4c, 0xdbfa, 0x4c32,
					  { 0xb1, 0x78, 0xc2, 0xf5, 0x68, 0xa7, 0x03, 0xb2 } };
static const GUID rg_iid_audio_client3 = { 0x7ed4ee07, 0x8e67, 0x4cd4,
					   { 0x8c, 0x1a, 0x2b, 0x7a, 0x59, 0x87, 0xad, 0x42 } };
static const GUID rg_iid_render_client = { 0xf294acfc, 0x3146, 0x4483,
					   { 0xa7, 0xbf, 0xad, 0xdc, 0xa7, 0xc2, 0x60, 0xe2 } };
static const GUID rg_subtype_ieee_float = { 0x00000003, 0x0000, 0x0010,
					    { 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71 } };

struct rg_audio {
	rg_audio_config config;
	rg_mixer *mixer;
	uint32_t sample_rate;

	IAudioClient *client;
	IAudioClient3 *client3;
	IAudioRenderClient *render;
	WAVEFORMATEX *device_format;
	UINT32 buffer_frames;
	float *scratch;		/* muted blocks render here and are thrown away */

	HANDLE buffer_event;
	HANDLE stop_event;
	HANDLE ready_event;
	HANDLE go_event;
	HANDLE started_event;
	HANDLE thread;

	volatile LONG running;
	volatile LONG underruns;
	volatile LONG device_open;
	volatile LONG hard_stop;	/* the loop must not touch any event again */
	volatile LONG device_lost;
};

static bool format_is_float_stereo(const WAVEFORMATEX *format)
{
	if (!format || format->nChannels != 2u || format->wBitsPerSample != 32u) {
		return false;
	}
	if (format->wFormatTag == WAVE_FORMAT_IEEE_FLOAT) {
		return true;
	}
	if (format->wFormatTag == WAVE_FORMAT_EXTENSIBLE &&
	    format->cbSize >= sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX)) {
		const WAVEFORMATEXTENSIBLE *extended = (const WAVEFORMATEXTENSIBLE *)format;

		return IsEqualGUID(&extended->SubFormat, &rg_subtype_ieee_float) != FALSE;
	}
	return false;
}

static void fill_float_stereo(WAVEFORMATEXTENSIBLE *format, uint32_t rate)
{
	memset(format, 0, sizeof(*format));
	format->Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
	format->Format.nChannels = 2;
	format->Format.nSamplesPerSec = rate;
	format->Format.wBitsPerSample = 32;
	format->Format.nBlockAlign = (WORD)(format->Format.nChannels *
					    format->Format.wBitsPerSample / 8u);
	format->Format.nAvgBytesPerSec =
		format->Format.nSamplesPerSec * format->Format.nBlockAlign;
	format->Format.cbSize = sizeof(*format) - sizeof(WAVEFORMATEX);
	format->Samples.wValidBitsPerSample = 32;
	format->dwChannelMask = SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT;
	format->SubFormat = rg_subtype_ieee_float;
}

/* Shared mode ignores the flags of a plain Initialize unless the stream is
 * event driven, so both paths request it; the client then wakes us on our event
 * instead of us polling a clock. */
static bool initialize_stream(IAudioClient *client, IAudioClient3 *client3,
			      const WAVEFORMATEX *format, uint32_t period)
{
	uint32_t minimum = 0;
	uint32_t maximum = 0;
	HRESULT hr = E_FAIL;
	bool initialized = false;

	if (client3) {
		UINT32 default_period = 0;
		UINT32 fundamental = 0;

		if (SUCCEEDED(client3->lpVtbl->GetSharedModeEnginePeriod(
			    client3, format, &default_period, &fundamental, &minimum,
			    &maximum)) &&
		    maximum >= minimum) {
			UINT32 frames = period;
			HRESULT stream;

			if (frames < minimum) {
				frames = minimum;
			}
			if (frames > maximum) {
				frames = maximum;
			}
			stream = client3->lpVtbl->InitializeSharedAudioStream(
				client3, AUDCLNT_STREAMFLAGS_EVENTCALLBACK, frames, format, NULL);
			initialized = SUCCEEDED(stream);
		}
	}

	if (!initialized) {
		REFERENCE_TIME duration =
			(REFERENCE_TIME)period * 10000000 / (REFERENCE_TIME)format->nSamplesPerSec;

		if (duration <= 0) {
			duration = 100000;
		}
		hr = client->lpVtbl->Initialize(client, AUDCLNT_SHAREMODE_SHARED,
						AUDCLNT_STREAMFLAGS_EVENTCALLBACK, duration, 0,
						format, NULL);
		initialized = SUCCEEDED(hr);
	}

	return initialized;
}

static bool open_device(rg_audio *audio)
{
	const WAVEFORMATEX *chosen = NULL;
	WAVEFORMATEXTENSIBLE requested;
	WAVEFORMATEX *closest = NULL;
	IMMDeviceEnumerator *enumerator = NULL;
	IMMDevice *device = NULL;
	IAudioClient *client = NULL;
	IAudioClient3 *client3 = NULL;
	IAudioRenderClient *render = NULL;
	WAVEFORMATEX *mix = NULL;
	UINT32 period;
	UINT32 buffer_frames = 0;
	bool ok = false;

	if (FAILED(CoCreateInstance(&rg_clsid_mm_enumerator, NULL, CLSCTX_ALL,
				    &rg_iid_mm_enumerator, (void **)&enumerator))) {
		goto done;
	}
	if (FAILED(enumerator->lpVtbl->GetDefaultAudioEndpoint(enumerator, eRender, eConsole,
							      &device))) {
		goto done;
	}
	if (FAILED(device->lpVtbl->Activate(device, &rg_iid_audio_client, CLSCTX_ALL, NULL,
					    (void **)&client))) {
		goto done;
	}
	if (FAILED(client->lpVtbl->QueryInterface(client, &rg_iid_audio_client3,
						  (void **)&client3))) {
		client3 = NULL;
	}
	if (FAILED(client->lpVtbl->GetMixFormat(client, &mix)) || !mix) {
		goto done;
	}
	/* Everything downstream divides by this: a device that reports nonsense is
	 * treated as no device at all. */
	if (mix->nSamplesPerSec < 8000u || mix->nSamplesPerSec > 384000u) {
		goto done;
	}

	period = audio->config.buffer_frames ? audio->config.buffer_frames
					     : RG_AUDIO_DEFAULT_FRAMES;

	if (format_is_float_stereo(mix)) {
		chosen = mix;
	} else {
		/* The mixer is stereo float; ask the engine for that at the device's
		 * own rate rather than converting every block. */
		fill_float_stereo(&requested, mix->nSamplesPerSec);
		/* S_FALSE carries a nearest match for exclusive mode; in shared mode
		 * only S_OK means the engine will actually run this format. */
		if (client->lpVtbl->IsFormatSupported(client, AUDCLNT_SHAREMODE_SHARED,
						      (const WAVEFORMATEX *)&requested,
						      &closest) == S_OK) {
			chosen = (const WAVEFORMATEX *)&requested;
		}
		CoTaskMemFree(closest);
	}
	if (!chosen) {
		goto done;
	}

	if (!initialize_stream(client, client3, chosen, period)) {
		goto done;
	}
	if (FAILED(client->lpVtbl->GetBufferSize(client, &buffer_frames)) || buffer_frames == 0u) {
		goto done;
	}

	audio->scratch = rg_calloc((size_t)buffer_frames * 2u, sizeof(float));
	if (!audio->scratch) {
		goto done;
	}
	audio->buffer_event = CreateEventW(NULL, FALSE, FALSE, NULL);
	if (!audio->buffer_event) {
		goto done;
	}
	if (FAILED(client->lpVtbl->SetEventHandle(client, audio->buffer_event))) {
		goto done;
	}
	if (FAILED(client->lpVtbl->GetService(client, &rg_iid_render_client, (void **)&render))) {
		goto done;
	}

	audio->client = client;
	audio->client3 = client3;
	audio->render = render;
	audio->device_format = mix;
	audio->sample_rate = chosen->nSamplesPerSec;
	audio->buffer_frames = buffer_frames;
	client = NULL;
	client3 = NULL;
	render = NULL;
	mix = NULL;
	ok = true;

done:
	if (mix) {
		CoTaskMemFree(mix);
	}
	if (render) {
		render->lpVtbl->Release(render);
	}
	if (client3) {
		client3->lpVtbl->Release(client3);
	}
	if (client) {
		client->lpVtbl->Release(client);
	}
	if (device) {
		device->lpVtbl->Release(device);
	}
	if (enumerator) {
		enumerator->lpVtbl->Release(enumerator);
	}

	return ok;
}

static void close_device(rg_audio *audio)
{
	if (audio->render) {
		audio->render->lpVtbl->Release(audio->render);
		audio->render = NULL;
	}
	if (audio->client3) {
		audio->client3->lpVtbl->Release(audio->client3);
		audio->client3 = NULL;
	}
	if (audio->client) {
		audio->client->lpVtbl->Release(audio->client);
		audio->client = NULL;
	}
	if (audio->device_format) {
		CoTaskMemFree(audio->device_format);
		audio->device_format = NULL;
	}
	if (audio->buffer_event) {
		CloseHandle(audio->buffer_event);
		audio->buffer_event = NULL;
	}
	rg_free(audio->scratch);
	audio->scratch = NULL;
}

/* The endpoint is gone: unplugged, disabled, or the audio service restarted.
 * Neither code is recoverable from inside this stream. */
static bool device_error(HRESULT result)
{
	return result == AUDCLNT_E_DEVICE_INVALIDATED || result == AUDCLNT_E_SERVICE_NOT_RUNNING;
}

/* One device period: hand the engine however much room it has left. Returns
 * false when the endpoint has gone away and the loop should unwind. */
static bool render_block(rg_audio *audio, bool *primed)
{
	UINT32 padding = 0;
	UINT32 frames;
	BYTE *data = NULL;
	HRESULT result;

	result = audio->client->lpVtbl->GetCurrentPadding(audio->client, &padding);
	if (device_error(result)) {
		return false;
	}
	if (FAILED(result) || padding >= audio->buffer_frames) {
		return true;
	}

	frames = audio->buffer_frames - padding;
	/* An empty buffer at wake-up means the engine ran dry since the last
	 * period: the render side missed its deadline. */
	if (*primed && padding == 0u) {
		InterlockedIncrement(&audio->underruns);
	}

	result = audio->render->lpVtbl->GetBuffer(audio->render, frames, &data);
	if (device_error(result)) {
		return false;
	}
	if (FAILED(result) || !data) {
		return true;
	}

	if (audio->config.mute) {
		/* Mute silences the output without pausing the graph, so voices keep
		 * ageing and releasing while the player is muted. */
		rg_mixer_render(audio->mixer, audio->scratch, frames);
		memset(data, 0, (size_t)frames * 2u * sizeof(float));
	} else {
		rg_mixer_render(audio->mixer, (float *)(void *)data, frames);
	}
	audio->render->lpVtbl->ReleaseBuffer(audio->render, frames, 0);
	*primed = true;

	return true;
}

static void render_loop(rg_audio *audio)
{
	bool primed = false;

	for (;;) {
		DWORD wait;

		/* The hard stop is checked before every touch of an event handle: if the
		 * main thread ever gave up waiting for this thread, those handles may be
		 * gone the moment this loop wakes up. */
		if (InterlockedCompareExchange(&audio->hard_stop, 1, 1) != 0) {
			break;
		}
		if (WaitForSingleObject(audio->stop_event, 0) == WAIT_OBJECT_0) {
			break;
		}
		wait = WaitForSingleObject(audio->buffer_event, RG_AUDIO_WAIT_MS);
		if (InterlockedCompareExchange(&audio->hard_stop, 1, 1) != 0) {
			break;
		}
		if (wait != WAIT_OBJECT_0) {
			continue;
		}
		if (!render_block(audio, &primed)) {
			InterlockedExchange(&audio->device_lost, 1);
			break;
		}
	}
}

static DWORD WINAPI audio_thread_main(void *context)
{
	rg_audio *audio = context;
	rg_av_task_begin task_begin = NULL;
	rg_av_task_end task_end = NULL;
	rg_av_set_priority task_priority = NULL;
	HMODULE avrt = NULL;
	HANDLE task = NULL;
	DWORD task_index = 0;
	HRESULT com;
	bool com_owned;

	com = CoInitializeEx(NULL, COINIT_MULTITHREADED);
	com_owned = SUCCEEDED(com);
	if (FAILED(com) && com != RPC_E_CHANGED_MODE) {
		SetEvent(audio->ready_event);
		return 0;
	}

	if (!open_device(audio)) {
		/* No endpoint (CI, RDP, remote session): the game runs silent. */
		close_device(audio);
		InterlockedExchange(&audio->device_open, 0);
		SetEvent(audio->ready_event);
		if (com_owned) {
			CoUninitialize();
		}
		return 0;
	}
	InterlockedExchange(&audio->device_open, 1);
	SetEvent(audio->ready_event);

	if (WaitForSingleObject(audio->go_event, RG_AUDIO_START_TIMEOUT_MS) != WAIT_OBJECT_0) {
		close_device(audio);
		if (com_owned) {
			CoUninitialize();
		}
		return 0;
	}

	avrt = LoadLibraryW(L"avrt.dll");
	if (avrt) {
		task_begin = (rg_av_task_begin)(void *)GetProcAddress(avrt,
								     "AvSetMmThreadCharacteristicsW");
		task_end = (rg_av_task_end)(void *)GetProcAddress(avrt,
								  "AvRevertMmThreadCharacteristics");
		task_priority = (rg_av_set_priority)(void *)GetProcAddress(avrt,
									  "AvSetMmThreadPriority");
		if (task_begin) {
			task = task_begin(L"Pro Audio", &task_index);
			if (task && task_priority) {
				task_priority(task, AVRT_PRIORITY_CRITICAL);
			}
		}
	}

	if (SUCCEEDED(audio->client->lpVtbl->Start(audio->client))) {
		InterlockedExchange(&audio->running, 1);
		SetEvent(audio->started_event);
		render_loop(audio);
		audio->client->lpVtbl->Stop(audio->client);
	} else {
		SetEvent(audio->started_event);
	}
	InterlockedExchange(&audio->running, 0);
	if (InterlockedCompareExchange(&audio->device_lost, 1, 1) != 0) {
		rg_diag_log("audio: render endpoint lost (unplugged or service restarted); "
			    "continuing silently");
	}

	if (task && task_end) {
		task_end(task);
	}
	if (avrt) {
		FreeLibrary(avrt);
	}
	close_device(audio);
	if (com_owned) {
		CoUninitialize();
	}

	return 0;
}

static void close_sync(rg_audio *audio)
{
	HANDLE *handles[4] = { &audio->stop_event, &audio->ready_event, &audio->go_event,
			       &audio->started_event };

	for (size_t i = 0; i < 4; i++) {
		if (*handles[i]) {
			CloseHandle(*handles[i]);
			*handles[i] = NULL;
		}
	}
}

/* Signals the loop to unwind and collects the thread. Returns false on timeout,
   in which case the thread handle and every event stay open. */
static bool join_thread(rg_audio *audio, DWORD timeout)
{
	InterlockedExchange(&audio->hard_stop, 1);
	SetEvent(audio->stop_event);
	if (WaitForSingleObject(audio->thread, timeout) != WAIT_OBJECT_0) {
		return false;
	}
	CloseHandle(audio->thread);
	audio->thread = NULL;
	return true;
}

/* Every failed start goes through here so a retry begins with no handles, no
   thread and no half-open device. */
static bool abandon_start(rg_audio *audio)
{
	rg_audio_stop(audio);
	InterlockedExchange(&audio->running, 0);
	return false;
}

static bool create_sync(rg_audio *audio)
{
	audio->stop_event = CreateEventW(NULL, TRUE, FALSE, NULL);
	audio->ready_event = CreateEventW(NULL, FALSE, FALSE, NULL);
	audio->go_event = CreateEventW(NULL, FALSE, FALSE, NULL);
	audio->started_event = CreateEventW(NULL, FALSE, FALSE, NULL);

	return audio->stop_event && audio->ready_event && audio->go_event &&
	       audio->started_event;
}

bool rg_audio_create(rg_audio **out_audio, const rg_audio_config *config)
{
	rg_audio *audio;

	if (!out_audio) {
		return false;
	}
	*out_audio = NULL;

	audio = rg_calloc(1, sizeof(*audio));
	if (!audio) {
		return false;
	}

	audio->config.sample_rate = (config && config->sample_rate) ? config->sample_rate
								    : RG_AUDIO_DEFAULT_RATE;
	audio->config.channels = 2;
	audio->config.buffer_frames = (config && config->buffer_frames)
					      ? config->buffer_frames
					      : RG_AUDIO_DEFAULT_FRAMES;
	audio->config.mute = config ? config->mute : false;
	audio->sample_rate = audio->config.sample_rate;

	audio->mixer = rg_mixer_create(audio->sample_rate, RG_AUDIO_MAX_VOICES);
	if (!audio->mixer) {
		rg_free(audio);
		return false;
	}

	*out_audio = audio;
	return true;
}

void rg_audio_destroy(rg_audio *audio)
{
	if (!audio) {
		return;
	}
	rg_audio_stop(audio);
	if (audio->thread) {
		/* The render thread never came back: it may still be inside
		 * rg_mixer_render, so freeing the mixer or closing its events here would
		 * be a use after free. Abandoning the whole object is the only safe
		 * move, and it is loud in the log. */
		rg_diag_log("audio: render thread still alive at destroy; leaking the audio "
			    "device rather than freeing memory it is reading");
		return;
	}
	rg_mixer_destroy(audio->mixer);
	close_sync(audio);
	rg_free(audio);
}

bool rg_audio_start(rg_audio *audio)
{
	if (!audio) {
		return false;
	}
	if (InterlockedCompareExchange(&audio->running, 1, 1) != 0) {
		return true;
	}
	/* A previous attempt that timed out leaves its thread behind; try to collect
	 * it rather than stacking a second one on top. */
	if (audio->thread && !join_thread(audio, 0)) {
		return false;
	}

	if (!create_sync(audio)) {
		close_sync(audio);
		return false;
	}

	InterlockedExchange(&audio->hard_stop, 0);
	InterlockedExchange(&audio->device_lost, 0);
	InterlockedExchange(&audio->device_open, 0);
	audio->thread = CreateThread(NULL, 0, audio_thread_main, audio, 0, NULL);
	if (!audio->thread) {
		close_sync(audio);
		return false;
	}

	if (WaitForSingleObject(audio->ready_event, RG_AUDIO_START_TIMEOUT_MS) != WAIT_OBJECT_0 ||
	    InterlockedCompareExchange(&audio->device_open, 0, 0) == 0) {
		return abandon_start(audio);
	}

	/* The endpoint's own rate wins: everything downstream is generated at it,
	 * so there is nothing to resample. Retuning in place keeps the pointer the
	 * game already holds and the voices it already queued. */
	rg_mixer_set_sample_rate(audio->mixer, audio->sample_rate);

	SetEvent(audio->go_event);
	if (WaitForSingleObject(audio->started_event, RG_AUDIO_START_TIMEOUT_MS) != WAIT_OBJECT_0) {
		rg_diag_log("audio: device did not start within %d ms", RG_AUDIO_START_TIMEOUT_MS);
		return abandon_start(audio);
	}
	if (InterlockedCompareExchange(&audio->running, 1, 1) == 0) {
		/* IAudioClient::Start refused the stream: leave nothing behind so the
		 * game can retry without walking the handle table. */
		rg_diag_log("audio: IAudioClient::Start refused the stream; running silently");
		return abandon_start(audio);
	}

	return true;
}

void rg_audio_stop(rg_audio *audio)
{
	if (!audio) {
		return;
	}
	if (!audio->thread) {
		close_sync(audio);
		return;
	}

	if (!join_thread(audio, RG_AUDIO_START_TIMEOUT_MS)) {
		/* Everything stays where it is: the thread may still read the events and
		 * the mixer, so a later stop or destroy can try the join again. */
		rg_diag_log("audio: render thread did not stop within %d ms",
			    RG_AUDIO_START_TIMEOUT_MS);
		InterlockedExchange(&audio->running, 0);
		return;
	}
	InterlockedExchange(&audio->running, 0);
	close_sync(audio);
}

void rg_audio_update(rg_audio *audio, const rg_audio_listener *listener)
{
	if (!audio) {
		return;
	}
	rg_mixer_set_listener(audio->mixer, listener);
}

rg_mixer *rg_audio_mixer(rg_audio *audio)
{
	return audio ? audio->mixer : NULL;
}

uint32_t rg_audio_sample_rate(const rg_audio *audio)
{
	return audio ? audio->sample_rate : 0u;
}

bool rg_audio_running(const rg_audio *audio)
{
	return audio && InterlockedCompareExchange((volatile LONG *)(void *)&audio->running, 1, 1) !=
				0;
}

uint32_t rg_audio_underruns(const rg_audio *audio)
{
	return audio ? (uint32_t)InterlockedCompareExchange(
			       (volatile LONG *)(void *)&audio->underruns, 0, 0)
		     : 0u;
}
