/* Stubs mínimos de newlib (no se usa E/S de ficheros) */
#include <sys/stat.h>
#include <errno.h>
int _close(int f) { return -1; }
int _fstat(int f, struct stat *st) { st->st_mode = S_IFCHR; return 0; }
int _getpid(void) { return 1; }
int _isatty(int f) { return 1; }
int _kill(int p, int s) { errno = EINVAL; return -1; }
int _lseek(int f, int p, int d) { return 0; }
int _read(int f, char *p, int n) { return 0; }
int _write(int f, char *p, int n) { return n; }
void _exit(int s) { while (1) { } }

extern char end;   /* definido en el linker script */
void *_sbrk(int incr)
{
    static char *heap = &end;
    char *prev = heap;
    heap += incr;
    return prev;
}
