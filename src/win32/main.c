#include <windows.h>
#include <shellapi.h>
#include <stdbool.h>
#include <stdio.h>
#include <wchar.h>

#include "diag.h"
#include "timestep.h"
#include "update.h"
#include "version.h"

/* Placeholder shell: one window, a message loop, and a fixed-timestep tick.
   Gameplay replaces app_tick; nothing else here should need to change. */

#define RG_WINDOW_CLASS L"RobotGameWindow"
#define RG_WINDOW_TITLE L"RobotGame"
#define RG_TICK_SECONDS (1.0 / 60.0)
#define RG_MAX_FRAME_SECONDS 0.25
#define RG_UPDATE_DONE (WM_APP + 1)

enum {
	RG_EXIT_OK = 0,
	RG_EXIT_UPDATE_APPLIED = 10,
	RG_EXIT_UPDATE_FAILED = 11
};

typedef struct {
	rg_clock clock;
	unsigned long long ticks;
	bool quit;
	HWND window;
	volatile LONG update_result;
	wchar_t status[160];
} rg_app;

static rg_app g_app;

static const wchar_t *find_argument(PWSTR command_line, const wchar_t *flag)
{
	const size_t length = wcslen(flag);
	const wchar_t *cursor = command_line;

	while (cursor && *cursor) {
		if (wcsncmp(cursor, flag, length) == 0 &&
		    (cursor[length] == L'\0' || cursor[length] == L' ' || cursor[length] == L'"')) {
			return cursor;
		}
		cursor++;
	}
	return NULL;
}

static bool has_flag(PWSTR command_line, const wchar_t *flag)
{
	return find_argument(command_line, flag) != NULL;
}

static void app_tick(void *context, double dt)
{
	rg_app *app = context;

	(void)dt;
	/* Fixed-step simulation goes here. */
	app->ticks++;
}

static void paint(rg_app *app, HWND window)
{
	PAINTSTRUCT paint_struct;
	RECT client;
	HDC dc;
	wchar_t text[256];
	HBRUSH background;

	dc = BeginPaint(window, &paint_struct);
	GetClientRect(window, &client);

	background = CreateSolidBrush(RGB(18, 20, 24));
	FillRect(dc, &client, background);
	DeleteObject(background);

	SetBkMode(dc, TRANSPARENT);
	SetTextColor(dc, RGB(226, 232, 240));

	swprintf(text, (size_t)(sizeof text / sizeof text[0]), L"RobotGame %s", rg_version_current());
	TextOutW(dc, 24, 24, text, (int)wcslen(text));

	swprintf(text, (size_t)(sizeof text / sizeof text[0]), L"ticks %llu  alpha %.2f",
		 app->ticks, rg_clock_alpha(&app->clock));
	TextOutW(dc, 24, 48, text, (int)wcslen(text));

	TextOutW(dc, 24, 72, app->status, (int)wcslen(app->status));

	EndPaint(window, &paint_struct);
}

static LRESULT CALLBACK window_proc(HWND window, UINT message, WPARAM wparam, LPARAM lparam)
{
	switch (message) {
	case WM_PAINT:
		paint(&g_app, window);
		return 0;
	case WM_KEYDOWN:
		if (wparam == VK_ESCAPE) {
			DestroyWindow(window);
		}
		return 0;
	case WM_DESTROY:
		g_app.quit = true;
		PostQuitMessage(0);
		return 0;
	case RG_UPDATE_DONE: {
		rg_update_result result = (rg_update_result)wparam;

		if (result == RG_UPDATE_RESULT_APPLIED) {
			DestroyWindow(window);
		} else if (result == RG_UPDATE_RESULT_FAILED) {
			wcscpy(g_app.status, L"update check failed (see RobotGame.log)");
			InvalidateRect(window, NULL, FALSE);
		} else {
			wcscpy(g_app.status, L"up to date");
			InvalidateRect(window, NULL, FALSE);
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

	InterlockedExchange(&g_app.update_result, (LONG)result);
	PostMessageW(window, RG_UPDATE_DONE, (WPARAM)result, 0);
	return 0;
}

static bool create_window(HINSTANCE instance)
{
	WNDCLASSEXW window_class;
	RECT rect = { 0, 0, 960, 540 };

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

	AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

	g_app.window = CreateWindowExW(0, RG_WINDOW_CLASS, RG_WINDOW_TITLE, WS_OVERLAPPEDWINDOW,
				       CW_USEDEFAULT, CW_USEDEFAULT, rect.right - rect.left,
				       rect.bottom - rect.top, NULL, NULL, instance, NULL);
	if (!g_app.window) {
		return false;
	}

	ShowWindow(g_app.window, SW_SHOW);
	UpdateWindow(g_app.window);
	return true;
}

static int run_windowed(HINSTANCE instance, bool skip_update)
{
	LARGE_INTEGER frequency;
	LARGE_INTEGER previous;
	HANDLE worker = NULL;

	rg_clock_init(&g_app.clock, RG_TICK_SECONDS, RG_MAX_FRAME_SECONDS);
	wcscpy(g_app.status, skip_update ? L"updates disabled" : L"checking for updates");

	if (!create_window(instance)) {
		rg_diag_log("app: could not create the window");
		return RG_EXIT_OK;
	}

	if (!skip_update) {
		worker = CreateThread(NULL, 0, update_thread, g_app.window, 0, NULL);
		if (!worker) {
			wcscpy(g_app.status, L"could not start the update check");
		}
	}

	QueryPerformanceFrequency(&frequency);
	QueryPerformanceCounter(&previous);

	while (!g_app.quit) {
		MSG message;

		while (PeekMessageW(&message, NULL, 0, 0, PM_REMOVE)) {
			if (message.message == WM_QUIT) {
				g_app.quit = true;
				break;
			}
			TranslateMessage(&message);
			DispatchMessageW(&message);
		}
		if (g_app.quit) {
			break;
		}

		{
			LARGE_INTEGER now;
			double frame;

			QueryPerformanceCounter(&now);
			frame = (double)(now.QuadPart - previous.QuadPart) / (double)frequency.QuadPart;
			previous = now;
			rg_clock_advance(&g_app.clock, frame, app_tick, &g_app);
		}

		InvalidateRect(g_app.window, NULL, FALSE);
		UpdateWindow(g_app.window);

		if (!PeekMessageW(&message, NULL, 0, 0, PM_NOREMOVE)) {
			Sleep(1);
		}
	}

	if (worker) {
		WaitForSingleObject(worker, 5000);
		CloseHandle(worker);
	}

	if (g_app.update_result == RG_UPDATE_RESULT_APPLIED) {
		return RG_EXIT_UPDATE_APPLIED;
	}
	return RG_EXIT_OK;
}

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE previous, PWSTR command_line, int show)
{
	const wchar_t *updated_from;
	bool headless;
	bool skip_update;
	int exit_code;

	(void)previous;
	(void)show;

	headless = has_flag(command_line, L"--update-only");
	skip_update = has_flag(command_line, L"--no-update");
	updated_from = find_argument(command_line, L"--updated-from=");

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

	return run_windowed(instance, skip_update);
}
