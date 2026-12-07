/*半主机bug修复补丁,by黄霄宇*/
#include <stdio.h>
#include <rt_sys.h>

/* 本文件是纯桩函数，参数一律不用，屏蔽 AC6 的 -Wunused-parameter 噪音 */
#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-parameter"
#endif

FILEHANDLE _sys_open(const char *name, int openmode)      { return 1; }
int  _sys_close(FILEHANDLE fh)                            { return 0; }
int  _sys_write(FILEHANDLE fh, const unsigned char *buf, unsigned len, int mode) { return 0; }
int  _sys_read(FILEHANDLE fh, unsigned char *buf, unsigned len, int mode)        { return -1; }
void _ttywrch(int ch)                                     { }
int  _sys_istty(FILEHANDLE fh)                            { return 0; }
int  _sys_seek(FILEHANDLE fh, long pos)                   { return -1; }
long _sys_flen(FILEHANDLE fh)                             { return 0; }
void _sys_exit(int return_code)                           { for (;;) {} }
char *_sys_command_string(char *cmd, int len)             { return cmd; }

#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
#pragma clang diagnostic pop
#endif
