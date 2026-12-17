#include "update.h"

#include <windows.h>
#include <winhttp.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>

#include "diag.h"
#include "release_json.h"
#include "update_logic.h"
#include "version.h"

#define RG_RELEASE_API "https://api.github.com/repos/MurderBot1/RobotProject/releases/latest"
#define RG_RELEASE_API_WIDE 	L"https://api.github.com/repos/MurderBot1/RobotProject/releases/latest"
#define RG_HTTP_TIMEOUT_MS 15000
#define RG_RELEASE_JSON_LIMIT (512u * 1024u)
#define RG_URL_LIMIT 2048

#define RG_SUFFIX_OLD L".old"
#define RG_SUFFIX_DOWNLOAD L".new-download"
#define RG_ARG_UPDATED_FROM L"--updated-from="

typedef struct {
	char *buffer;
	size_t length;
	size_t capacity;
	HANDLE file;
} rg_sink;

static bool sink_write(rg_sink *sink, const char *data, size_t length)
{
	if (sink->file) {
		DWORD written = 0;

		if (!WriteFile(sink->file, data, (DWORD)length, &written, NULL) || written != length) {
			return false;
		}
		sink->length += length;
		return true;
	}

	if (sink->length + length + 1 > sink->capacity) {
		return false;
	}

	memcpy(sink->buffer + sink->length, data, length);
	sink->length += length;
	sink->buffer[sink->length] = '\0';
	return true;
}

/* GETs url with WinHTTP and streams the body into sink. Returns the HTTP status
   code, or 0 when the request never completed. */
static DWORD http_fetch(const wchar_t *url, rg_sink *sink)
{
	URL_COMPONENTS parts;
	wchar_t host[256] = { 0 };
	wchar_t path[RG_URL_LIMIT] = { 0 };
	wchar_t extra[RG_URL_LIMIT] = { 0 };
	wchar_t target[RG_URL_LIMIT * 2] = { 0 };
	wchar_t agent[128] = { 0 };
	char agent_narrow[128];
	DWORD status = 0;
	HINTERNET session = NULL;
	HINTERNET connect = NULL;
	HINTERNET request = NULL;
	BOOL secure;

	snprintf(agent_narrow, sizeof agent_narrow, "RobotGame/%s", rg_version_current());
	if (MultiByteToWideChar(CP_UTF8, 0, agent_narrow, -1, agent, 128) == 0) {
		return 0;
	}

	ZeroMemory(&parts, sizeof parts);
	parts.dwStructSize = sizeof parts;
	parts.lpszHostName = host;
	parts.dwHostNameLength = (DWORD)(sizeof host / sizeof host[0]) - 1;
	parts.lpszUrlPath = path;
	parts.dwUrlPathLength = (DWORD)(sizeof path / sizeof path[0]) - 1;
	parts.lpszExtraInfo = extra;
	parts.dwExtraInfoLength = (DWORD)(sizeof extra / sizeof extra[0]) - 1;

	if (!WinHttpCrackUrl(url, 0, 0, &parts)) {
		return 0;
	}
	secure = parts.nScheme == INTERNET_SCHEME_HTTPS;

	if (swprintf(target, (size_t)(sizeof target / sizeof target[0]), L"%ls%ls", path, extra) < 0) {
		return 0;
	}

#ifdef WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY
	session = WinHttpOpen(agent, WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME,
			      WINHTTP_NO_PROXY_BYPASS, 0);
#endif
	if (!session) {
		session = WinHttpOpen(agent, WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME,
				      WINHTTP_NO_PROXY_BYPASS, 0);
	}
	if (!session) {
		return 0;
	}

	WinHttpSetTimeouts(session, RG_HTTP_TIMEOUT_MS, RG_HTTP_TIMEOUT_MS, RG_HTTP_TIMEOUT_MS,
			   RG_HTTP_TIMEOUT_MS);

	{
		DWORD protocols = WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_2;
#ifdef WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_3
		protocols |= WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_3;
#endif
		WinHttpSetOption(session, WINHTTP_OPTION_SECURE_PROTOCOLS, &protocols, sizeof protocols);
	}

	connect = WinHttpConnect(session, host, parts.nPort, 0);
	if (!connect) {
		goto done;
	}

	request = WinHttpOpenRequest(connect, L"GET", target, NULL, WINHTTP_NO_REFERER,
				     WINHTTP_DEFAULT_ACCEPT_TYPES, secure ? WINHTTP_FLAG_SECURE : 0);
	if (!request) {
		goto done;
	}

	WinHttpAddRequestHeaders(request,
				 L"Accept: application/vnd.github+json\r\n"
				 L"X-GitHub-Api-Version: 2022-11-28\r\n",
				 (DWORD)-1L, WINHTTP_ADDREQ_FLAG_ADD);

	if (!WinHttpSendRequest(request, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0,
				0)) {
		goto done;
	}
	if (!WinHttpReceiveResponse(request, NULL)) {
		goto done;
	}

	{
		DWORD size = sizeof status;

		if (!WinHttpQueryHeaders(request, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
					 WINHTTP_HEADER_NAME_BY_INDEX, &status, &size,
					 WINHTTP_NO_HEADER_INDEX)) {
			goto done;
		}
	}
	if (status != 200) {
		goto done;
	}

	for (;;) {
		DWORD available = 0;

		if (!WinHttpQueryDataAvailable(request, &available)) {
			status = 0;
			goto done;
		}
		if (available == 0) {
			break;
		}

		while (available > 0) {
			char chunk[8192];
			DWORD want = available < sizeof chunk ? available : (DWORD)sizeof chunk;
			DWORD read = 0;

			if (!WinHttpReadData(request, chunk, want, &read) || read == 0) {
				status = 0;
				goto done;
			}
			if (!sink_write(sink, chunk, read)) {
				status = 0;
				goto done;
			}
			available -= read;
		}
	}

done:
	if (request) {
		WinHttpCloseHandle(request);
	}
	if (connect) {
		WinHttpCloseHandle(connect);
	}
	if (session) {
		WinHttpCloseHandle(session);
	}
	return status;
}

static char *fetch_latest_release_json(DWORD *out_status)
{
	rg_sink sink = { 0 };
	DWORD status;

	sink.capacity = RG_RELEASE_JSON_LIMIT;
	sink.buffer = malloc(sink.capacity);
	if (!sink.buffer) {
		return NULL;
	}
	sink.buffer[0] = '\0';

	status = http_fetch(RG_RELEASE_API_WIDE, &sink);
	if (out_status) {
		*out_status = status;
	}
	if (status != 200) {
		free(sink.buffer);
		return NULL;
	}
	return sink.buffer;
}

static bool download_asset(const wchar_t *url, const wchar_t *destination, size_t *out_bytes)
{
	rg_sink sink = { 0 };
	DWORD status;

	sink.file = CreateFileW(destination, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL,
				NULL);
	if (sink.file == INVALID_HANDLE_VALUE) {
		return false;
	}

	status = http_fetch(url, &sink);
	CloseHandle(sink.file);

	if (out_bytes) {
		*out_bytes = sink.length;
	}
	return status == 200;
}

/* Largest download we are willing to inspect or swap in. */
#define RG_DOWNLOAD_INSPECTION_LIMIT (64u * 1024u * 1024u)

static char *read_whole_file(const wchar_t *path, size_t *out_length)
{
	HANDLE file = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING,
				  FILE_ATTRIBUTE_NORMAL, NULL);
	LARGE_INTEGER size;
	char *contents;
	DWORD read = 0;

	if (file == INVALID_HANDLE_VALUE) {
		return NULL;
	}
	if (!GetFileSizeEx(file, &size) || size.QuadPart <= 0 ||
	    (unsigned long long)size.QuadPart > RG_DOWNLOAD_INSPECTION_LIMIT) {
		CloseHandle(file);
		return NULL;
	}

	contents = malloc((size_t)size.QuadPart);
	if (!contents) {
		CloseHandle(file);
		return NULL;
	}
	if (!ReadFile(file, contents, (DWORD)size.QuadPart, &read, NULL) || read != size.QuadPart) {
		free(contents);
		CloseHandle(file);
		return NULL;
	}

	CloseHandle(file);
	if (out_length) {
		*out_length = (size_t)read;
	}
	return contents;
}

static bool file_carries_version(const wchar_t *path, const char *tag)
{
	const char *version = tag;
	size_t length = 0;
	char *contents = read_whole_file(path, &length);
	bool found;

	if (!contents) {
		return false;
	}

	if (*version == 'v' || *version == 'V') {
		version++;
	}
	found = rg_update_payload_matches_version(contents, length, version);
	free(contents);
	return found;
}

static bool file_looks_like_exe(const wchar_t *path)
{
	HANDLE file = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING,
				  FILE_ATTRIBUTE_NORMAL, NULL);
	char magic[2] = { 0 };
	DWORD read = 0;
	bool ok;

	if (file == INVALID_HANDLE_VALUE) {
		return false;
	}

	ok = ReadFile(file, magic, 2, &read, NULL) != 0 && read == 2 && magic[0] == 'M' &&
	     magic[1] == 'Z';
	CloseHandle(file);
	return ok;
}

static bool swap_and_relaunch(const wchar_t *exe_path, const wchar_t *new_path, bool headless)
{
	wchar_t old_path[MAX_PATH];
	wchar_t command[MAX_PATH * 3];
	STARTUPINFOW startup;
	PROCESS_INFORMATION info;
	BOOL started;
	DWORD pid = GetCurrentProcessId();

	if (swprintf(old_path, MAX_PATH, L"%ls" RG_SUFFIX_OLD L"%lu", exe_path, (unsigned long)pid) < 0) {
		return false;
	}

	/* Windows refuses to delete a running image but allows renaming it, so the
	   running binary steps aside and the download takes its name. */
	if (!MoveFileExW(exe_path, old_path, MOVEFILE_REPLACE_EXISTING)) {
		rg_diag_log("update: could not rename the running binary (error %lu)", GetLastError());
		return false;
	}

	if (!MoveFileExW(new_path, exe_path, MOVEFILE_REPLACE_EXISTING)) {
		DWORD error = GetLastError();

		MoveFileExW(old_path, exe_path, MOVEFILE_REPLACE_EXISTING);
		rg_diag_log("update: could not move the download into place (error %lu)", error);
		return false;
	}

	if (swprintf(command, (size_t)(sizeof command / sizeof command[0]),
		     L"\"%ls\" " RG_ARG_UPDATED_FROM L"\"%ls\"%ls", exe_path, old_path,
		     headless ? L" --update-only" : L"") < 0) {
		return false;
	}

	ZeroMemory(&startup, sizeof startup);
	startup.cb = sizeof startup;
	ZeroMemory(&info, sizeof info);

	started = CreateProcessW(exe_path, command, NULL, NULL, FALSE, 0, NULL, NULL, &startup, &info);
	if (started) {
		CloseHandle(info.hThread);
		CloseHandle(info.hProcess);
	}

	return started != FALSE;
}

rg_update_result rg_update_run(bool headless)
{
	wchar_t exe_path[MAX_PATH];
	wchar_t download_path[MAX_PATH];
	wchar_t url_wide[RG_URL_LIMIT];
	char *json;
	char tag[128];
	char url[RG_URL_LIMIT];
	rg_update_decision decision;
	rg_version latest;
	size_t bytes = 0;
	DWORD status = 0;

	rg_path_exe(exe_path, MAX_PATH);
	if (swprintf(download_path, MAX_PATH, L"%ls" RG_SUFFIX_DOWNLOAD, exe_path) < 0) {
		return RG_UPDATE_RESULT_FAILED;
	}
	DeleteFileW(download_path);

	json = fetch_latest_release_json(&status);
	if (!json) {
		rg_diag_log("update: could not read %s (HTTP status %lu)", RG_RELEASE_API,
			    (unsigned long)status);
		return RG_UPDATE_RESULT_FAILED;
	}

	if (!rg_json_find_string(json, "tag_name", tag, sizeof tag)) {
		free(json);
		rg_diag_log("update: latest release has no tag_name");
		return RG_UPDATE_RESULT_FAILED;
	}

	decision = rg_update_decide(rg_version_current(), tag, &latest);
	if (decision == RG_UPDATE_INDETERMINATE) {
		free(json);
		rg_diag_log("update: cannot compare version %s with tag \"%s\"", rg_version_current(), tag);
		return RG_UPDATE_RESULT_FAILED;
	}
	if (decision == RG_UPDATE_UP_TO_DATE) {
		free(json);
		rg_diag_log("update: version %s is current (latest tag %s)", rg_version_current(), tag);
		return RG_UPDATE_RESULT_NOTHING;
	}

	rg_diag_log("update: version %s is older than %s", rg_version_current(), tag);

	if (!rg_json_find_asset_url(json, RG_ASSET_NAME, url, sizeof url)) {
		free(json);
		rg_diag_log("update: release %s has no " RG_ASSET_NAME " asset", tag);
		return RG_UPDATE_RESULT_FAILED;
	}
	free(json);

	if (MultiByteToWideChar(CP_UTF8, 0, url, -1, url_wide, RG_URL_LIMIT) == 0) {
		return RG_UPDATE_RESULT_FAILED;
	}

	if (!download_asset(url_wide, download_path, &bytes)) {
		DeleteFileW(download_path);
		rg_diag_log("update: download of %s failed", url);
		return RG_UPDATE_RESULT_FAILED;
	}

	if (!file_looks_like_exe(download_path)) {
		DeleteFileW(download_path);
		rg_diag_log("update: download was not a Windows executable (%lu bytes)", (unsigned long)bytes);
		return RG_UPDATE_RESULT_FAILED;
	}

	if (!file_carries_version(download_path, tag)) {
		DeleteFileW(download_path);
		rg_diag_log("update: the downloaded binary does not report version %s", tag);
		return RG_UPDATE_RESULT_FAILED;
	}

	rg_diag_log("update: downloaded %lu bytes of %s", (unsigned long)bytes, tag);

	if (!swap_and_relaunch(exe_path, download_path, headless)) {
		DeleteFileW(download_path);
		return RG_UPDATE_RESULT_FAILED;
	}

	rg_diag_log("update: swapped in %s, launched the successor and exiting", tag);
	return RG_UPDATE_RESULT_APPLIED;
}

void rg_update_cleanup_leftovers(void)
{
	wchar_t exe_path[MAX_PATH];
	wchar_t directory[MAX_PATH];
	wchar_t pattern[MAX_PATH * 2];
	WIN32_FIND_DATAW entry;
	HANDLE search;
	int removed = 0;

	rg_path_exe(exe_path, MAX_PATH);
	rg_path_exe_dir(directory, MAX_PATH);
	if (directory[0] == L'\0') {
		return;
	}

	if (swprintf(pattern, (size_t)(sizeof pattern / sizeof pattern[0]), L"%ls%ls" RG_SUFFIX_OLD L"*",
		     directory, exe_path + wcslen(directory)) < 0) {
		return;
	}

	search = FindFirstFileW(pattern, &entry);
	if (search != INVALID_HANDLE_VALUE) {
		do {
			wchar_t victim[MAX_PATH * 2];

			if (entry.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
				continue;
			}
			if (swprintf(victim, (size_t)(sizeof victim / sizeof victim[0]), L"%ls%ls", directory,
				     entry.cFileName) < 0) {
				continue;
			}
			if (DeleteFileW(victim)) {
				removed++;
			}
		} while (FindNextFileW(search, &entry));
		FindClose(search);
	}

	if (swprintf(pattern, (size_t)(sizeof pattern / sizeof pattern[0]), L"%ls" RG_SUFFIX_DOWNLOAD,
		     exe_path) >= 0) {
		DeleteFileW(pattern);
	}

	if (removed > 0) {
		rg_diag_log("update: removed %d leftover binaries from earlier updates", removed);
	}
}
