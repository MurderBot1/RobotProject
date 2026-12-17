#include "diag.h"

#include <windows.h>

#include <stdarg.h>
#include <stdio.h>

#define RG_LOG_NAME L"RobotGame.log"

static void exe_dir_raw(wchar_t *buffer, size_t capacity)
{
	DWORD length;

	if (capacity == 0) {
		return;
	}

	buffer[0] = L'\0';
	length = GetModuleFileNameW(NULL, buffer, (DWORD)capacity);
	if (length == 0 || length >= capacity) {
		buffer[0] = L'\0';
		return;
	}

	for (size_t i = length; i > 0; i--) {
		if (buffer[i - 1] == L'\\' || buffer[i - 1] == L'/') {
			buffer[i] = L'\0';
			return;
		}
	}
}

void rg_path_exe(wchar_t *buffer, size_t capacity)
{
	if (capacity == 0) {
		return;
	}
	if (GetModuleFileNameW(NULL, buffer, (DWORD)capacity) == 0) {
		buffer[0] = L'\0';
	}
}

void rg_path_exe_dir(wchar_t *buffer, size_t capacity)
{
	exe_dir_raw(buffer, capacity);
}

void rg_diag_log(const char *format, ...)
{
	wchar_t directory[MAX_PATH];
	wchar_t path[MAX_PATH];
	char line[1024];
	SYSTEMTIME now;
	HANDLE file;
	DWORD written;
	va_list args;
	int head;
	int body;

	exe_dir_raw(directory, MAX_PATH);
	if (directory[0] == L'\0') {
		return;
	}

	if (swprintf(path, MAX_PATH, L"%ls%ls", directory, RG_LOG_NAME) < 0) {
		return;
	}

	GetSystemTime(&now);
	head = snprintf(line, sizeof line, "%04u-%02u-%02uT%02u:%02u:%02uZ ", now.wYear, now.wMonth,
			now.wDay, now.wHour, now.wMinute, now.wSecond);
	if (head < 0 || (size_t)head >= sizeof line) {
		return;
	}

	va_start(args, format);
	body = vsnprintf(line + head, sizeof line - (size_t)head - 2, format, args);
	va_end(args);

	if (body < 0 || (size_t)body >= sizeof line - (size_t)head - 2) {
		body = (int)(sizeof line - (size_t)head - 3);
	}
	line[head + body] = '\n';
	line[head + body + 1] = '\0';

	file = CreateFileW(path, FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
			   NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
	if (file == INVALID_HANDLE_VALUE) {
		return;
	}
	WriteFile(file, line, (DWORD)(head + body + 1), &written, NULL);
	CloseHandle(file);
}
