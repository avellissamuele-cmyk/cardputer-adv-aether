Import("env")
import os
import shutil

def generate_sd_binaries(source, target, env):
    project_dir = env.subst("$PROJECT_DIR")
    build_dir = env.subst("$BUILD_DIR")
    dist_dir = os.path.join(project_dir, "dist")
    os.makedirs(dist_dir, exist_ok=True)

    app_bin = os.path.join(build_dir, "firmware.bin")
    bootloader_bin = os.path.join(build_dir, "bootloader.bin")
    partitions_bin = os.path.join(build_dir, "partitions.bin")
    boot_app0 = os.path.join(
        env.PioPlatform().get_package_dir("framework-arduinoespressif32"),
        "tools", "partitions", "boot_app0.bin"
    )

    # 1) Copy application binary for M5Launcher SD Card (0x10000 slot, fastest load)
    sd_app_out = os.path.join(dist_dir, "AETHER_ADV_SD.bin")
    shutil.copyfile(app_bin, sd_app_out)
    print(f"[AETHER // ADV] SD Launcher binary ready -> {sd_app_out}")

    # 2) Build full merged 0x0 image (works in M5Launcher, M5Burner & WebFlasher)
    esptool_dir = env.PioPlatform().get_package_dir("tool-esptoolpy")
    esptool_py = os.path.join(esptool_dir, "esptool.py")
    merged_out = os.path.join(dist_dir, "AETHER_ADV_Merged_0x0.bin")

    cmd_parts = [
        f'"{env.subst("$PYTHONEXE")}"',
        f'"{esptool_py}"',
        "--chip", "esp32s3",
        "merge_bin",
        "-o", f'"{merged_out}"',
        "--flash_mode", "dio",
        "--flash_freq", "80m",
        "--flash_size", "8MB",
        "0x0000", f'"{bootloader_bin}"',
        "0x8000", f'"{partitions_bin}"',
    ]
    if os.path.isfile(boot_app0):
        cmd_parts.extend(["0xe000", f'"{boot_app0}"'])
    cmd_parts.extend(["0x10000", f'"{app_bin}"'])

    ret = env.Execute(" ".join(cmd_parts))
    if ret == 0:
        print(f"[AETHER // ADV] Full 0x0 merged binary ready -> {merged_out}")

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", generate_sd_binaries)
