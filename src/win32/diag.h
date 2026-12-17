#ifndef RG_WIN32_DIAG_H
#define RG_WIN32_DIAG_H

#include <stdbool.h>
#include <wchar.h>

/* Appends one line to RobotGame.log next to the executable. The log is how the
   updater's behaviour can be inspected after a silent swap, and the relaunched
   process appends to the same file. */
void rg_diag_log(const char *format, ...);

/* Absolute path of the running executable. */
void rg_path_exe(wchar_t *buffer, size_t capacity);
/* Directory of the running executable, with a trailing separator. */
void rg_path_exe_dir(wchar_t *buffer, size_t capacity);

#endif
