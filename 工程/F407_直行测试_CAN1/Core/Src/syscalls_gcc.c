/* GNU/newlib retargets. ARM Compiler uses its own C library instead. */
#if defined(__GNUC__) && !defined(__ARMCC_VERSION)
#include "platform.h"
#include "stm32f4xx.h"
#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>
#include <stdint.h>
#include <stddef.h>
extern char _heap_start, _heap_end;
void *_sbrk(ptrdiff_t increment)
{
  static char *current;
  char *previous;
  if (!current) current = &_heap_start;
  if (increment < 0 || (uintptr_t)increment > (uintptr_t)(&_heap_end - current)) {
    errno = ENOMEM; return (void *)-1;
  }
  previous = current; current += increment; return previous;
}
int _write(int fd, const char *data, int length)
{
  int offset = 0;
  if (fd != 1 && fd != 2) { errno = EBADF; return -1; }
  if (!data || length < 0) { errno = EINVAL; return -1; }
  while (offset < length) {
    char text[65]; int n = length - offset;
    if (n > 64) n = 64;
    for (int i = 0; i < n; ++i) text[i] = data[offset+i];
    text[n] = 0; platform_uart_write(text); offset += n;
  }
  return length;
}
int _read(int fd, char *data, int length)
{
  int n = 0;
  if (fd != 0) { errno = EBADF; return -1; }
  if (!data || length < 0) { errno = EINVAL; return -1; }
  while (n < length && platform_uart_read_byte((uint8_t *)&data[n])) ++n;
  if (!n && length) { errno = EAGAIN; return -1; }
  return n;
}
int _close(int fd) { if (fd >= 0 && fd <= 2) return 0; errno=EBADF; return -1; }
int _fstat(int fd, struct stat *st) {
  if (!st || fd < 0 || fd > 2) { errno=EBADF; return -1; }
  st->st_mode=S_IFCHR; return 0;
}
int _isatty(int fd) { if (fd >= 0 && fd <= 2) return 1; errno=EBADF; return 0; }
int _lseek(int fd, int offset, int whence) { (void)fd; (void)offset; (void)whence; errno=ESPIPE; return -1; }
int _getpid(void) { return 1; }
int _kill(int pid,int signal) { (void)pid; (void)signal; errno=ENOSYS; return -1; }
void _exit(int status) { (void)status; __disable_irq(); for (;;) { } }
#endif
