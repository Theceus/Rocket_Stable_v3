/*
 * syscalls.c —— 裸机（newlib-nano）底层系统调用桩
 *
 * 背景：newlib-nano 的 sprintf / abort 等内部会引用一组 _close/_read/_write/
 *       _sbrk/_exit/_fstat/… 底层接口；裸机（无操作系统）下没人提供它们，
 *       链接时报 "undefined reference to `_write'" 等错误。
 *
 * 官方做法 --specs=nosys.specs 能提供桩，但每次链接都会打印 8 条
 * "XXX is not implemented and will always fail" 警告（对初学者很吵）。
 * 本文件自己提供等价桩——它们是"已实现"的函数而非 nosys 的"未实现"桩，
 * 因此构建输出保持干净。
 *
 * 火箭固件不做文件 I/O（sprintf 只写 OLED 显示缓冲）、也不做动态内存
 * （全部静态分配），所以下面的桩在运行时永远不会被真正调用，只为满足链接。
 * 日后若用到文件操作或 malloc，需要换成真实实现。
 */

#include <errno.h>
#include <stddef.h>
#include <sys/stat.h>

/* newlib 内部接口（公开头文件里没有声明），显式给出原型，
   避免 -Wall 的 -Wmissing-prototypes 警告 */
int   _close(int fd);
int   _lseek(int fd, int offset, int whence);
int   _read(int fd, char *buf, int len);
int   _write(int fd, const char *buf, int len);
int   _fstat(int fd, struct stat *st);
int   _isatty(int fd);
int   _getpid(void);
int   _kill(int pid, int sig);
void  _exit(int status);
void *_sbrk(ptrdiff_t incr);

/* ---- 文件/IO 类：不会用到（无文件操作），仅为满足链接 ---- */
int _close(int fd)                           { (void)fd; errno = EBADF; return -1; }
int _lseek(int fd, int offset, int whence)   { (void)fd; (void)offset; (void)whence; errno = EBADF; return -1; }
int _read(int fd, char *buf, int len)        { (void)fd; (void)buf; (void)len; errno = EBADF; return -1; }
int _write(int fd, const char *buf, int len) { (void)fd; (void)buf; (void)len; errno = EBADF; return -1; }
int _fstat(int fd, struct stat *st)          { (void)fd; (void)st; errno = EBADF; return -1; }
int _isatty(int fd)                          { (void)fd; errno = EBADF; return 0; }

/* ---- 进程/信号类：裸机没有进程概念 ---- */
int _getpid(void)                            { return 1; }
int _kill(int pid, int sig)                  { (void)pid; (void)sig; errno = EINVAL; return -1; }

/* ---- 程序终止：main 是死循环不会退出；abort() 会调它，但运行期不会走到。
     用 WFI 让 CPU  halt ---- */
void _exit(int status)                       { (void)status; while (1) { __asm volatile ("wfi"); } }

/* ---- 动态内存：火箭固件全静态分配，不调用 malloc。
     日后若用 malloc，需要真实堆（按链接脚本向上生长） ---- */
void *_sbrk(ptrdiff_t incr)                  { (void)incr; errno = ENOMEM; return (void *)-1; }
