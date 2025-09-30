add_rules("mode.debug", "mode.release")

set_toolchains("gcc")  -- 强制使用GCC工具链，因为opendroneid内有gcc拓展宏
set_arch("x86") -- 强制使用32位，因为没有安装64位gcc


target("parse")
    set_kind("binary")
    add_files("src/*.cpp")    
    -- 添加头文件包含路径
    --add_includedirs("include/esp_wifi")
    add_includedirs("include/opendroneid")
    add_files("include/opendroneid/opendroneid.c")
    --add_includedirs("include/esp_common")
    --add_includedirs("include/esp_hw_support")
    --add_includedirs("include/esp_event")
    --add_includedirs("include/others")
    
    