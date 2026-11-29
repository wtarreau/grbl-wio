/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - what newlib-nano needs from the system: only the heap, which
 * grows from the end of the .bss up to the stack's reserved area.
 */
#include <errno.h>
#include <stddef.h>

extern char end[], _sstack[];

void *_sbrk(ptrdiff_t incr)
{
	static char *brk = end;
	char *prev = brk;

	if (brk + incr > _sstack) {
		errno = ENOMEM;
		return (void *)-1;
	}
	brk += incr;
	return prev;
}

/* stdio is linked in but never used on a file: these only fail */
#include <sys/stat.h>
#include "board.h"

int _close(int fd) { errno = EBADF; return -1; }
int _read(int fd, void *buf, size_t len) { errno = EBADF; return -1; }
int _write(int fd, const void *buf, size_t len) { errno = EBADF; return -1; }
int _lseek(int fd, int off, int whence) { errno = EBADF; return -1; }
int _isatty(int fd) { return 0; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { errno = EINVAL; return -1; }

int _fstat(int fd, struct stat *st)
{
	st->st_mode = S_IFCHR;
	return 0;
}

/* abort() and exit(): restart */
void _exit(int status)
{
	NVIC_SystemReset();
	while (1)
		;
}
