# Post-build: produce a single flash-at-0x0 image (bootloader + partitions + app)
Import("env")

APP_BIN = "$BUILD_DIR/${PROGNAME}.bin"
MERGED = "$BUILD_DIR/gridrunner_merged.bin"

def merge_bin(source, target, env):
    tool = env.subst("$OBJCOPY")
    # older platforms ship esptool.py (run via python); newer ones ship a native executable
    prefix = ['"$PYTHONEXE"'] if tool.endswith(".py") else []
    images = env.Flatten(env.get("FLASH_EXTRA_IMAGES", [])) + ["$ESP32_APP_OFFSET", APP_BIN]
    cmd = prefix + ['"%s"' % tool, "--chip", "esp32s3", "merge_bin",
                    "--flash_mode", "dio", "--flash_size", "8MB", "-o", MERGED] + images
    if env.Execute(" ".join(cmd)):
        env.Exit(1)

env.AddPostAction(APP_BIN, merge_bin)
