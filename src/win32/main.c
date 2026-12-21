#include <windows.h>
#include <windowsx.h>
#include <shellapi.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>

#include "diag.h"
#include "game.h"
#include "rg_gfx.h"
#include "rg_input.h"
#include "timestep.h"
#include "update.h"
#include "version.h"

/* The Win32 shell.
 *
 * Owns the window, the message pump, the input snapshot and the frame loop. The
 * game (src/game) owns everything else: it is created with the window handle,
 * gets one frame call per iteration, and hands back false when it wants to exit.
 * Update plumbing (self-updater on a background thread) is unchanged from the
 * bootstrap: the game must not care that it exists. */

#define RG_WINDOW_CLASS L"RobotGameWindow"
#define RG_WINDOW_TITLE L"RobotGame"
#define RG_UPDATE_DONE (WM_APP + 1)
#define RG_DEFAULT_WIDTH 2560
#define RG_DEFAULT_HEIGHT 1440

enum {
	RG_EXIT_OK = 0,
	RG_EXIT_UPDATE_APPLIED = 10,
	RG_EXIT_UPDATE_FAILED = 11,
	RG_EXIT_NO_RENDERER = 20
};

typedef struct {
	HWND window;
	rg_input input;
	bool quit;
	bool borderless;
	bool wireframe;
	double time;
	uint32_t pass_mask;
	volatile LONG update_result;
	wchar_t status[160];
	RECT windowed_rect;
} rg_shell;

static rg_shell g_shell;

/* --- command line --- */

static bool has_flag(PWSTR command_line, const wchar_t *flag)
{
	const size_t length = wcslen(flag);
	const wchar_t *cursor = command_line;

	while (cursor && *cursor) {
		if (wcsncmp(cursor, flag, length) == 0 &&
		    (cursor[length] == L'\0' || cursor[length] == L' ' || cursor[length] == L'"')) {
			return true;
		}
		cursor++;
	}
	return false;
}

static const wchar_t *find_argument(PWSTR command_line, const wchar_t *flag)
{
	const size_t length = wcslen(flag);
	const wchar_t *cursor = command_line;

	while (cursor && *cursor) {
		if (wcsncmp(cursor, flag, length) == 0) {
			return cursor;
		}
		cursor++;
	}
	return NULL;
}

static void argument_value(PWSTR command_line, const wchar_t *flag, wchar_t *buffer, size_t capacity)
{
	const wchar_t *found = find_argument(command_line, flag);
	size_t length = 0;

	buffer[0] = L'\0';
	if (!found) {
		return;
	}
	/* `--flag=value` and `--flag value` are the same thing, and neither depends
	   on where the flag sits on the command line. */
	found += wcslen(flag);
	if (*found == L'=') {
		found++;
	}
	while (*found == L' ') {
		found++;
	}
	while (found[length] && found[length] != L' ' && found[length] != L'"' &&
	       length + 1 < capacity) {
		buffer[length] = found[length];
		length++;
	}
	buffer[length] = L'\0';
}

/* Reads a path argument. A quoted path may contain spaces; an unquoted one ends
   at the next space, so `--capture frame.png --size 2560x1440 --scene noon`
   parses the way it reads the way everything else on the command line does. */
static void argument_path(PWSTR command_line, const wchar_t *flag, wchar_t *buffer, size_t capacity)
{
	const wchar_t *found = find_argument(command_line, flag);
	bool quoted = false;
	size_t length = 0;

	buffer[0] = L'\0';
	if (!found) {
		return;
	}
	found += wcslen(flag);
	if (*found == L'=') {
		found++;
	}
	while (*found == L' ') {
		found++;
	}
	if (*found == L'"') {
		quoted = true;
		found++;
	}
	while (found[length] && length + 1 < capacity &&
	       (quoted ? found[length] != L'"' : found[length] != L' ' && found[length] != L'"')) {
		buffer[length] = found[length];
		length++;
	}
	buffer[length] = L'\0';
}

static char rg_ascii_lower(char c)
{
	return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

static void argument_number(PWSTR command_line, const wchar_t *flag, uint32_t *out_value)
{
	wchar_t buffer[32];

	argument_value(command_line, flag, buffer, sizeof buffer / sizeof buffer[0]);
	if (buffer[0] == L'=') {
		memmove(buffer, buffer + 1, sizeof buffer - sizeof buffer[0]);
	}
	if (buffer[0]) {
		unsigned long parsed = wcstoul(buffer, NULL, 10);

		if (parsed > 0 && parsed < 100000ul) {
			*out_value = (uint32_t)parsed;
		}
	}
}

static BOOL WINAPI console_handler(DWORD signal)
{
	if (signal == CTRL_C_EVENT || signal == CTRL_CLOSE_EVENT) {
		g_shell.quit = true;
		return TRUE;
	}
	return FALSE;
}

/* --- input plumbing --- */

static void feed_key(WPARAM vk, bool down)
{
	rg_input_key(&g_shell.input, (uint32_t)vk, down);
}

static void toggle_borderless(HWND window, bool *borderless, RECT *windowed_rect)
{
	if (!*borderless) {
		GetWindowRect(window, windowed_rect);
		SetWindowLongPtrW(window, GWL_STYLE, WS_POPUP | WS_VISIBLE);
		SetWindowPos(window, HWND_TOP, 0, 0, GetSystemMetrics(SM_CXSCREEN),
			     GetSystemMetrics(SM_CYSCREEN), SWP_FRAMECHANGED);
		*borderless = true;
	} else {
		SetWindowLongPtrW(window, GWL_STYLE, WS_OVERLAPPEDWINDOW | WS_VISIBLE);
		SetWindowPos(window, HWND_TOP, windowed_rect->left, windowed_rect->top,
			     windowed_rect->right - windowed_rect->left,
			     windowed_rect->bottom - windowed_rect->top, SWP_FRAMECHANGED);
		*borderless = false;
	}
}

static LRESULT CALLBACK window_proc(HWND window, UINT message, WPARAM wparam, LPARAM lparam)
{
	switch (message) {
	case WM_CLOSE:
		DestroyWindow(window);
		return 0;
	case WM_DESTROY:
		g_shell.quit = true;
		PostQuitMessage(0);
		return 0;
	case WM_KEYDOWN:
		if (wparam == VK_ESCAPE && !(lparam & (1 << 30))) {
			DestroyWindow(window);
			return 0;
		}
		if (wparam == VK_F11 && !(lparam & (1 << 30))) {
			toggle_borderless(window, &g_shell.borderless, &g_shell.windowed_rect);
		}
		if (wparam == VK_F3 && !(lparam & (1 << 30))) {
			g_shell.wireframe = !g_shell.wireframe;
		}
		feed_key(wparam, true);
		return 0;
	case WM_KEYUP:
		feed_key(wparam, false);
		return 0;
	case WM_SYSKEYDOWN:
		if (wparam == VK_RETURN || wparam == VK_F4) {
			return DefWindowProcW(window, message, wparam, lparam);
		}
		feed_key(wparam, true);
		return 0;
	case WM_SYSKEYUP:
		feed_key(wparam, false);
		return 0;
	case WM_CHAR: {
		char text = (char)(wparam & 0x7f);

		if (text >= 32 && text < 127) {
			rg_input_char(&g_shell.input, text);
		}
		return 0;
	}
	case WM_LBUTTONDOWN:
	case WM_RBUTTONDOWN:
	case WM_MBUTTONDOWN: {
		/* Clicking the render target captures the mouse for look control. */
		uint32_t button = message == WM_LBUTTONDOWN   ? RG_MOUSE_LEFT
				  : message == WM_RBUTTONDOWN ? RG_MOUSE_RIGHT
							      : RG_MOUSE_MIDDLE;

		rg_input_mouse_button(&g_shell.input, button, true);
		if (!g_shell.input.mouse_captured) {
			RECT client;

			GetClientRect(window, &client);
			MapWindowPoints(window, NULL, (POINT *)&client, 2);
			ClipCursor(&client);
			g_shell.input.mouse_captured = true;
		}
		return 0;
	}
	case WM_LBUTTONUP:
		rg_input_mouse_button(&g_shell.input, RG_MOUSE_LEFT, false);
		return 0;
	case WM_RBUTTONUP:
		rg_input_mouse_button(&g_shell.input, RG_MOUSE_RIGHT, false);
		return 0;
	case WM_MBUTTONUP:
		rg_input_mouse_button(&g_shell.input, RG_MOUSE_MIDDLE, false);
		return 0;
	case WM_MOUSEWHEEL:
		rg_input_mouse_wheel(&g_shell.input, (float)GET_WHEEL_DELTA_WPARAM(wparam) / 120.0f);
		return 0;
	case WM_MOUSEMOVE:
		rg_input_mouse_move(&g_shell.input, GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam), false);
		return 0;
	case WM_KILLFOCUS:
		ClipCursor(NULL);
		g_shell.input.mouse_captured = false;
		rg_input_mouse_leave(&g_shell.input);
		return 0;
	case RG_UPDATE_DONE: {
		rg_update_result result = (rg_update_result)wparam;

		if (result == RG_UPDATE_RESULT_APPLIED) {
			DestroyWindow(window);
		} else if (result == RG_UPDATE_RESULT_FAILED) {
			wcscpy(g_shell.status, L"update check failed (see RobotGame.log)");
		} else {
			wcscpy(g_shell.status, L"up to date");
		}
		return 0;
	}
	default:
		break;
	}

	return DefWindowProcW(window, message, wparam, lparam);
}

static DWORD WINAPI update_thread(void *parameter)
{
	HWND window = (HWND)parameter;
	rg_update_result result = rg_update_run(false);

	InterlockedExchange(&g_shell.update_result, (LONG)result);
	PostMessageW(window, RG_UPDATE_DONE, (WPARAM)result, 0);
	return 0;
}

/* --- XInput, loaded at run time so a machine without it still runs --- */

typedef struct {
	WORD buttons;
	BYTE left_trigger;
	BYTE right_trigger;
	SHORT thumb_lx;
	SHORT thumb_ly;
	SHORT thumb_rx;
	SHORT thumb_ry;
} rg_xinput_gamepad;

typedef struct {
	DWORD packet;
	rg_xinput_gamepad gamepad;
} rg_xinput_state;

typedef DWORD(WINAPI *rg_xinput_get_state_fn)(DWORD index, rg_xinput_state *state);

static rg_xinput_get_state_fn load_xinput(void)
{
	static const wchar_t *names[] = { L"xinput1_4.dll", L"xinput1_3.dll", L"xinput9_1_0.dll" };
	size_t i;

	for (i = 0; i < sizeof names / sizeof names[0]; i++) {
		HMODULE module = LoadLibraryW(names[i]);

		if (module) {
			rg_xinput_get_state_fn function =
				(rg_xinput_get_state_fn)(void *)GetProcAddress(module, "XInputGetState");

			if (function) {
				return function;
			}
		}
	}
	return NULL;
}

static void poll_pads(rg_xinput_get_state_fn get_state)
{
	uint32_t index;

	if (!get_state) {
		return;
	}

	for (index = 0; index < RG_INPUT_MAX_PADS; index++) {
		rg_xinput_state state;
		rg_pad_state pad;

		memset(&pad, 0, sizeof pad);
		memset(&state, 0, sizeof state);
		if (get_state(index, &state) != 0) {
			rg_input_set_pad(&g_shell.input, index, &pad);
			continue;
		}

		pad.connected = true;
		pad.buttons = state.gamepad.buttons;
		pad.left_x = (float)state.gamepad.thumb_lx / 32767.0f;
		pad.left_y = (float)state.gamepad.thumb_ly / 32767.0f;
		pad.right_x = (float)state.gamepad.thumb_rx / 32767.0f;
		pad.right_y = (float)state.gamepad.thumb_ry / 32767.0f;
		pad.left_trigger = (float)state.gamepad.left_trigger / 255.0f;
		pad.right_trigger = (float)state.gamepad.right_trigger / 255.0f;
		rg_input_set_pad(&g_shell.input, index, &pad);
	}
}

/* --- window --- */

static bool create_window(HINSTANCE instance, int width, int height, bool hidden)
{
	WNDCLASSEXW window_class;
	RECT rect = { 0, 0, width, height };
	DWORD style = WS_OVERLAPPEDWINDOW;
	DWORD extended = 0;
	int x = CW_USEDEFAULT;
	int y = CW_USEDEFAULT;

	ZeroMemory(&window_class, sizeof window_class);
	window_class.cbSize = sizeof window_class;
	window_class.style = CS_HREDRAW | CS_VREDRAW;
	window_class.lpfnWndProc = window_proc;
	window_class.hInstance = instance;
	window_class.hCursor = LoadCursorW(NULL, IDC_ARROW);
	window_class.hbrBackground = NULL;
	window_class.lpszClassName = RG_WINDOW_CLASS;

	if (!RegisterClassExW(&window_class)) {
		return false;
	}

	/* A capture run renders through the full pipeline into a window that is
	   never shown: no WS_VISIBLE, no ShowWindow, and NOACTIVATE plus TOOLWINDOW
	   keep it out of the taskbar and out of Alt-Tab, so a render never takes
	   focus from whoever is using the machine. A D3D11 swapchain presents to a
	   hidden window perfectly well. */
	if (hidden) {
		style = WS_POPUP;
		extended = WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW;
		rect.right = width;
		rect.bottom = height;
		x = 0;
		y = 0;
	} else {
		AdjustWindowRect(&rect, style, FALSE);
	}

	g_shell.window = CreateWindowExW(extended, RG_WINDOW_CLASS, RG_WINDOW_TITLE, style, x, y,
					 rect.right - rect.left, rect.bottom - rect.top, NULL, NULL,
					 instance, NULL);
	if (!g_shell.window) {
		return false;
	}

	if (hidden) {
		return true;
	}

	ShowWindow(g_shell.window, SW_SHOW);
	UpdateWindow(g_shell.window);
	return true;
}

/* --- run --- */

static int run_windowed(HINSTANCE instance, PWSTR command_line, bool skip_update, bool sound,
			bool mute, const wchar_t *capture_dir)
{
	rg_game_config config;
	rg_game *game = NULL;
	rg_xinput_get_state_fn xinput;
	LARGE_INTEGER frequency;
	LARGE_INTEGER previous;
	HANDLE worker = NULL;
	wchar_t size_argument[32];
	int width = RG_DEFAULT_WIDTH;
	int height = RG_DEFAULT_HEIGHT;
	char capture_path[512];
	char scene_name[64];
	bool capture;
	int exit_code = RG_EXIT_OK;

	capture = capture_dir && capture_dir[0];
	capture_path[0] = '\0';
	scene_name[0] = '\0';
	if (capture) {
		WideCharToMultiByte(CP_UTF8, 0, capture_dir, -1, capture_path, (int)sizeof capture_path,
				    NULL, NULL);
	}

	argument_value(command_line, L"--size=", size_argument, sizeof size_argument / sizeof size_argument[0]);
	if (size_argument[0]) {
		int parsed_width = 0;
		int parsed_height = 0;

		if (swscanf(size_argument, L"%dx%d", &parsed_width, &parsed_height) == 2 &&
		    parsed_width >= 320 && parsed_height >= 240) {
			width = parsed_width;
			height = parsed_height;
		}
	}

	{
		wchar_t passes_argument[32];

		argument_value(command_line, L"--passes=", passes_argument,
			       sizeof passes_argument / sizeof passes_argument[0]);
		if (passes_argument[0]) {
			unsigned long parsed = wcstoul(passes_argument, NULL, 0);

			if (parsed > 0 && parsed <= 0xfffful) {
				g_shell.pass_mask = (uint32_t)parsed;
			}
		}
	}

	memset(&config, 0, sizeof config);
	config.width = (uint32_t)width;
	config.height = (uint32_t)height;
	config.audio = sound;
	config.muted = capture || mute;
	config.vsync = !capture;
	config.capture_dir = capture ? capture_path : NULL;

	/* `--capture some/where.png` shoots one frame to one file; `--scene` picks
	   which showcase scene, `--frames` how many frames to let it settle first. */
	if (capture) {
		size_t length = strlen(capture_path);

		if (length > 4 && rg_ascii_lower(capture_path[length - 1]) == 'g' &&
		    rg_ascii_lower(capture_path[length - 2]) == 'n' &&
		    rg_ascii_lower(capture_path[length - 3]) == 'p' && capture_path[length - 4] == '.') {
			wchar_t scene_argument[64];

			config.capture_file = capture_path;
			config.capture_dir = NULL;
			argument_value(command_line, L"--scene", scene_argument,
				       sizeof scene_argument / sizeof scene_argument[0]);
			if (scene_argument[0]) {
				WideCharToMultiByte(CP_UTF8, 0, scene_argument, -1, scene_name,
						    (int)sizeof scene_name, NULL, NULL);
				config.capture_scene = scene_name;
			}
			argument_number(command_line, L"--frames", &config.capture_frames);
		}
	}

	if (!create_window(instance, width, height, capture)) {
		rg_diag_log("app: could not create the window");
		return RG_EXIT_OK;
	}

	rg_diag_log("app: window %dx%d, capture %s", width, height, capture ? "on" : "off");

	if (!skip_update && !capture) {
		worker = CreateThread(NULL, 0, update_thread, g_shell.window, 0, NULL);
	}

	game = rg_game_create(g_shell.window, &config);
	if (!game) {
		rg_diag_log("app: game creation failed");
		if (worker) {
			WaitForSingleObject(worker, 5000);
			CloseHandle(worker);
		}
		return RG_EXIT_NO_RENDERER;
	}

	xinput = load_xinput();
	QueryPerformanceFrequency(&frequency);
	QueryPerformanceCounter(&previous);

	while (!g_shell.quit) {
		MSG message;
		LARGE_INTEGER now;
		double frame_seconds;

		rg_input_begin_frame(&g_shell.input, g_shell.time);
		poll_pads(xinput);

		while (PeekMessageW(&message, NULL, 0, 0, PM_REMOVE)) {
			if (message.message == WM_QUIT) {
				g_shell.quit = true;
				break;
			}
			TranslateMessage(&message);
			DispatchMessageW(&message);
		}
		if (g_shell.quit) {
			break;
		}

		/* Relative mouse look while the cursor is captured. */
		if (g_shell.input.mouse_captured) {
			POINT cursor;
			RECT client;
			int center_x;
			int center_y;

			GetClientRect(g_shell.window, &client);
			center_x = (client.right - client.left) / 2;
			center_y = (client.bottom - client.top) / 2;
			if (GetCursorPos(&cursor)) {
				POINT local = cursor;

				ScreenToClient(g_shell.window, &local);
				rg_input_mouse_move(&g_shell.input, local.x - center_x, local.y - center_y,
						    true);
				local.x = center_x;
				local.y = center_y;
				ClientToScreen(g_shell.window, &local);
				SetCursorPos(local.x, local.y);
			}
		}

		QueryPerformanceCounter(&now);
		frame_seconds = (double)(now.QuadPart - previous.QuadPart) / (double)frequency.QuadPart;
		previous = now;
		g_shell.time += frame_seconds;
		if (frame_seconds > 0.25) {
			frame_seconds = 0.25;
		}

		rg_game_set_wireframe(game, g_shell.wireframe);
		if (g_shell.pass_mask) {
			rg_game_set_pass_mask(game, g_shell.pass_mask);
		}

		if (!rg_game_frame(game, &g_shell.input, frame_seconds)) {
			break;
		}
		rg_input_end_frame(&g_shell.input);
	}

	if (g_shell.input.mouse_captured) {
		ClipCursor(NULL);
	}

	rg_game_log_summary(game);
	if (capture && !rg_game_capture_done(game)) {
		exit_code = RG_EXIT_NO_RENDERER;
	}
	rg_game_destroy(game);

	if (worker) {
		WaitForSingleObject(worker, 5000);
		CloseHandle(worker);
	}

	if (g_shell.update_result == RG_UPDATE_RESULT_APPLIED) {
		exit_code = RG_EXIT_UPDATE_APPLIED;
	}

	return exit_code;
}

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE previous, PWSTR command_line, int show)
{
	const wchar_t *updated_from;
	wchar_t capture_argument[512];
	bool headless;
	bool skip_update;
	bool sound;
	bool capture;
	int exit_code;

	(void)previous;
	(void)show;

	if (has_flag(command_line, L"--wireframe")) {
		g_shell.wireframe = true;
	}
	headless = has_flag(command_line, L"--update-only");
	skip_update = has_flag(command_line, L"--no-update");
	sound = !has_flag(command_line, L"--no-sound");
	updated_from = find_argument(command_line, L"--updated-from=");

	SetUnhandledExceptionFilter(NULL);
	SetConsoleCtrlHandler(console_handler, TRUE);

	argument_path(command_line, L"--capture", capture_argument,
		      sizeof capture_argument / sizeof capture_argument[0]);
	capture = find_argument(command_line, L"--capture") != NULL;
	if (capture && !capture_argument[0]) {
		wcscpy(capture_argument, L"renders/ROBO-5");
	}

	rg_diag_log("app: RobotGame %s starting (%s)%s%s", rg_version_current(),
		    headless ? "update-only" : "windowed", skip_update ? ", updates disabled" : "",
		    updated_from ? ", replaced an earlier binary" : "");

	rg_update_cleanup_leftovers();

	if (headless) {
		rg_update_result result = skip_update ? RG_UPDATE_RESULT_NOTHING : rg_update_run(true);

		exit_code = result == RG_UPDATE_RESULT_APPLIED  ? RG_EXIT_UPDATE_APPLIED
			   : result == RG_UPDATE_RESULT_FAILED ? RG_EXIT_UPDATE_FAILED
							       : RG_EXIT_OK;
		rg_diag_log("app: update-only run finished with exit code %d", exit_code);
		return exit_code;
	}

	return run_windowed(instance, command_line, skip_update, sound,
			    has_flag(command_line, L"--mute"), capture ? capture_argument : NULL);
}
