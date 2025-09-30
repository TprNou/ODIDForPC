xmake.lua内
set_toolchains("gcc")  -- 强制使用GCC工具链，因为opendroneid内有gcc拓展宏
set_arch("x86") -- 强制使用32位，因为没有安装64位gcc

mini_esp_wifi.h和mini_wifi.h是原项目相关头文件的缩减版本，仅保留了部分有限的定义和功能，避免编译错误。

main.c的主函数不是最终版本。调用emu_callback()函数，将进行模拟解析。
由于源程序测试时未开启蓝牙功能，只尝试抽离了wifi的解析部分。

include路径内仅opendroneid下文件有效，其余仅作移植参考