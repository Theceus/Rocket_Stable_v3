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
 * 火箭固件不做文件 I/O（sprintf 只写 OLED 显示缓冲），文件/IO 类桩在运行时
 * 不会被真正调用，只为满足链接。
 * 注意：_sbrk 不能是假桩！newlib 的 printf/sprintf 浮点路径（_dtoa_r 等）
 * 内部会通过 _malloc_r → _sbrk_r 申请临时缓冲；若 _sbrk 恒返回 -1，malloc
 * 得到坏指针且不校验，就会向 0x00000000 写入 → 总线错误 → 硬 fault
 * （2026-12-30 实测：固件启动即崩在 _dtoa_r，板子"没反应"）。
 * 下面的 _sbrk 提供真实堆：从链接脚本的 end（.bss 末尾）向上生长，
 * 上限 4KB，剩余 ~13KB 留给栈，足够本固件使用。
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

/* ---- 动态内存：真实堆（newlib 的 printf 浮点路径内部会调 malloc，见文件头注释）----
     堆从链接脚本的 end（.bss 末尾，已 8 字节对齐）向上生长；
     上限 end+4KB，其余 ~13KB 留给栈（本固件调用链很浅，实测够用）。
     _sbrk(0) 仅查询当前断点（newlib 初始化 __malloc_sbrk_start 时会调用）。 */
extern char end;      /* 链接脚本 PROVIDE(end = .)：.bss 末尾 */
extern char _estack;  /* 链接脚本：栈顶 0x20005000（备用参照） */

void *_sbrk(ptrdiff_t incr)
{
    static char *heap_end = NULL;
    char *prev;

    if (heap_end == NULL) {
        heap_end = &end;
    }
    prev = heap_end;

    char *next  = heap_end + incr;
    char *limit = &end + 0x1000;   /* 堆上限：end + 4KB */

    if (next > limit || (incr < 0 && next < &end)) {
        errno = ENOMEM;
        return (void *)-1;
    }

    heap_end = next;
    return prev;
}
