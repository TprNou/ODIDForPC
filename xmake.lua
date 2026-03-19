add_rules("mode.debug", "mode.release")

set_toolchains("gcc")  -- 强制使用GCC工具链，因为opendroneid内有gcc拓展宏
--set_arch("x86") -- 强制使用32位，因为没有安装64位gcc


--    add_requires("hdf5")
  --  add_requires("zlib")
    --add_requires("matio")
target("parse")
    set_kind("binary")
    add_files("src/serial.cpp")    
    -- 添加头文件包含路径
    --add_includedirs("include/esp_wifi")
    add_includedirs("include/opendroneid")
    add_files("include/opendroneid/opendroneid.c")
    --add_includedirs("include/esp_common")
    --add_includedirs("include/esp_hw_support")
    --add_includedirs("include/esp_event")
    --add_includedirs("include/others")

-- target("mat")
--     set_kind("binary")
--     add_files("src/mat.cpp")    
--     add_includedirs("include/opendroneid")
--     add_includedirs("include/matlab")
--     add_files("include/opendroneid/opendroneid.c")
--     add_linkdirs("lib/win64/mingw64")
--     --add_packages("matio")
--     add_links("./lib/win64/mingw64/libmat")
--     add_links("./lib/win64/mingw64/libeng")
--     add_links("./lib/win64/mingw64/libmex")
--     add_links("./lib/win64/mingw64/libmx")
    

target("test")
    set_kind("binary")
    add_files("src/test.cpp")    

    
    