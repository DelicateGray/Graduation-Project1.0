/* 纯无头静态垫片：屏蔽 vs_get_api.c 中仅作 GUI 弹窗兜底的 MessageBoxA，
 * 消除 rp_sim_runner.exe 对 USER32.dll 的静态导入依赖，从而兼容无界面批处理会话与沙盒目录。
 * 不修改 CarSim 安装/文档目录内的原始 vs_get_api.c。
 */
#include <windows.h>

static int WINAPI rp_headless_messagebox(HWND hWnd, LPCSTR lpText, LPCSTR lpCaption, UINT uType) {
    (void)hWnd;
    (void)lpText;
    (void)lpCaption;
    (void)uType;
    return 0;
}

#ifdef MessageBoxA
#undef MessageBoxA
#endif
#define MessageBoxA rp_headless_messagebox

#include "vs_get_api.c"
