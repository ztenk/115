#!/usr/bin/env bash
set -e

mkdir -p workspace && cd workspace
git clone --recursive https://github.com/cyyself/esp32-euicc.git
mkdir -p esp32-euicc/third_party
git clone --recursive https://github.com/onomondo/onomondo-uicc.git esp32-euicc/third_party/onomondo-uicc

cd esp32-euicc

# 1. Chia phan vung Flash rieng biet: euicc (NVS) & uicc_fs (SPIFFS)
cat << 'EOF' > partitions.csv
# Name,   Type, SubType, Offset,   Size,     Flags
nvs,      data, nvs,     0x9000,   0x6000,
phy_init, data, phy,     0xf000,   0x1000,
factory,  app,  factory, 0x10000,  0x240000,
euicc,    data, nvs,     0x250000, 0x100000,
uicc_fs,  data, spiffs,  0x350000, 0x0B0000,
EOF

cat << 'EOF' >> firmware/sdkconfig.defaults
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
CONFIG_SPIFFS_MAX_PARTITIONS=2
CONFIG_TINYUSB_ENABLED=y
CONFIG_BT_ENABLED=y
CONFIG_BT_NIMBLE_ENABLED=y
EOF

# 2. Lop cau noi C cho onomondo-uicc
mkdir -p firmware/c_src
cat << 'EOF' > firmware/c_src/uicc_bridge.h
#ifndef UICC_BRIDGE_H
#define UICC_BRIDGE_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void uicc_bridge_init(void);
void uicc_bridge_reset(void);
size_t uicc_bridge_get_atr(uint8_t *atr_buf, size_t max_len);
size_t uicc_bridge_transceive(const uint8_t *cmd, size_t cmd_len, uint8_t *resp, size_t max_resp);
int uicc_bridge_write_file(const char *rel_path, const uint8_t *data, size_t len);
int uicc_bridge_format_storage(void);
#ifdef __cplusplus
}
#endif
#endif
EOF

cat << 'EOF' > firmware/c_src/uicc_port.c
#include "uicc_bridge.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_spiffs.h"
#include "esp_log.h"
#include "onomondo/softsim/softsim.h"
#include "onomondo/softsim/context.h"

static const char *TAG = "UICC_PORT";
static struct ss_context *g_ss_ctx = NULL;
const char *ss_storage_path = "/uicc";

static const uint8_t ONOMONDO_ATR[] = {
    0x3B, 0x9F, 0x96, 0x80, 0x1F, 0x87, 0x80, 0x31,
    0xE0, 0x73, 0xFE, 0x21, 0x1B, 0x67, 0x4A, 0x4C,
    0x75, 0x30, 0x34, 0x05, 0x4B, 0xA9
};

void uicc_bridge_init(void) {
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/uicc",
        .partition_label = "uicc_fs",
        .max_files = 16,
        .format_if_mount_failed = true
    };
    if (esp_vfs_spiffs_register(&conf) != ESP_OK) {
        ESP_LOGE(TAG, "Mount /uicc failed");
        return;
    }
    if (!g_ss_ctx) g_ss_ctx = ss_new_ctx();
    if (g_ss_ctx) ss_reset(g_ss_ctx);
}

void uicc_bridge_reset(void) {
    if (g_ss_ctx) ss_reset(g_ss_ctx);
}

size_t uicc_bridge_get_atr(uint8_t *atr_buf, size_t max_len) {
    if (max_len < sizeof(ONOMONDO_ATR)) return 0;
    memcpy(atr_buf, ONOMONDO_ATR, sizeof(ONOMONDO_ATR));
    return sizeof(ONOMONDO_ATR);
}

size_t uicc_bridge_transceive(const uint8_t *cmd, size_t cmd_len, uint8_t *resp, size_t max_resp) {
    if (!g_ss_ctx || !cmd || cmd_len < 4) {
        if (max_resp >= 2) { resp[0] = 0x6F; resp[1] = 0x00; return 2; }
        return 0;
    }
    uint8_t *out_ptr = NULL;
    size_t out_len = ss_application_apdu_transceive(g_ss_ctx, &out_ptr, cmd, cmd_len);
    if (out_ptr && out_len > 0 && out_len <= max_resp) {
        memcpy(resp, out_ptr, out_len);
        free(out_ptr);
        return out_len;
    }
    if (out_ptr) free(out_ptr);
    if (max_resp >= 2) { resp[0] = 0x67; resp[1] = 0x00; return 2; }
    return 0;
}

int uicc_bridge_write_file(const char *rel_path, const uint8_t *data, size_t len) {
    char full_path[128];
    snprintf(full_path, sizeof(full_path), "/uicc/%s", rel_path);
    FILE *f = fopen(full_path, "wb");
    if (!f) return -1;
    size_t w = fwrite(data, 1, len, f);
    fclose(f);
    return (w == len) ? 0 : -1;
}

int uicc_bridge_format_storage(void) {
    if (esp_spiffs_format("uicc_fs") == ESP_OK) {
        uicc_bridge_reset();
        return 0;
    }
    return -1;
}
EOF

# 3. Module Rust dual_sim.rs (Nut BOOT GPIO 0, NVS, Dinh tuyen APDU)
mkdir -p firmware/src/idf
cat << 'EOF' > firmware/src/idf/dual_sim.rs
use std::ffi::CString;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::gpio::{Gpio0, PinDriver, Pull};
use esp_idf_svc::nvs::{EspNvs, NvsDefault};

pub static ACTIVE_MODE: AtomicU8 = AtomicU8::new(0);
pub static CARD_RESET_PENDING: AtomicBool = AtomicBool::new(false);

extern "C" {
    fn uicc_bridge_init();
    fn uicc_bridge_reset();
    fn uicc_bridge_get_atr(atr_buf: *mut u8, max_len: usize) -> usize;
    fn uicc_bridge_transceive(cmd: *const u8, cmd_len: usize, resp: *mut u8, max_resp: usize) -> usize;
    fn uicc_bridge_write_file(rel_path: *const core::ffi::c_char, data: *const u8, len: usize) -> i32;
    fn uicc_bridge_format_storage() -> i32;
}

pub fn init_onomondo_uicc(saved_mode: u8) {
    unsafe { uicc_bridge_init(); }
    set_mode(saved_mode);
}

pub fn current_mode() -> u8 {
    ACTIVE_MODE.load(Ordering::SeqCst)
}

pub fn set_mode(mode: u8) {
    let normalized = if mode == 0 { 0 } else { 1 };
    ACTIVE_MODE.store(normalized, Ordering::SeqCst);
    if normalized == 1 {
        unsafe { uicc_bridge_reset(); }
        log::info!(">>> CHE DO 1: ONOMONDO-UICC (SoftSIM) <<<");
    } else {
        log::info!(">>> CHE DO 0: ESP32-EUICC (eSIM SGP.22) <<<");
    }
    CARD_RESET_PENDING.store(true, Ordering::SeqCst);
}

pub fn toggle_mode() -> u8 {
    let next = if current_mode() == 0 { 1 } else { 0 };
    set_mode(next);
    next
}

pub fn get_onomondo_atr() -> Vec<u8> {
    let mut buf = vec![0u8; 32];
    let len = unsafe { uicc_bridge_get_atr(buf.as_mut_ptr(), buf.len()) };
    buf.truncate(len);
    buf
}

pub fn try_handle_mgmt_apdu(cmd: &[u8]) -> Option<Vec<u8>> {
    if cmd.len() < 4 || cmd[0] != 0xFF {
        return None;
    }
    match cmd[1] {
        0x01 => {
            set_mode(cmd.get(2).copied().unwrap_or(0));
            Some(vec![0x90, 0x00])
        }
        0x02 => {
            if cmd.len() < 7 { return Some(vec![0x67, 0x00]); }
            let lc = cmd[4] as usize;
            if cmd.len() < 5 + lc || lc < 2 { return Some(vec![0x67, 0x00]); }
            let payload = &cmd[5..5 + lc];
            let path_len = payload[0] as usize;
            if payload.len() < 1 + path_len { return Some(vec![0x67, 0x00]); }
            let path_str = match core::str::from_utf8(&payload[1..1 + path_len]) {
                Ok(s) => s,
                Err(_) => return Some(vec![0x6A, 0x80]),
            };
            let file_data = &payload[1 + path_len..];
            let c_path = match CString::new(path_str) {
                Ok(c) => c,
                Err(_) => return Some(vec![0x6A, 0x80]),
            };
            let rc = unsafe {
                uicc_bridge_write_file(c_path.as_ptr(), file_data.as_ptr(), file_data.len())
            };
            if rc == 0 { Some(vec![0x90, 0x00]) } else { Some(vec![0x6F, 0x00]) }
        }
        0x03 => {
            let rc = unsafe { uicc_bridge_format_storage() };
            if rc == 0 { Some(vec![0x90, 0x00]) } else { Some(vec![0x6F, 0x00]) }
        }
        0x04 => Some(vec![current_mode(), 0x90, 0x00]),
        _ => Some(vec![0x6D, 0x00]),
    }
}

pub fn transceive_onomondo(cmd: &[u8]) -> Vec<u8> {
    let mut resp = vec![0u8; 260];
    let len = unsafe {
        uicc_bridge_transceive(cmd.as_ptr(), cmd.len(), resp.as_mut_ptr(), resp.len())
    };
    resp.truncate(len);
    resp
}

pub fn spawn_boot_button_watcher(gpio0: Gpio0, mut nvs: EspNvs<NvsDefault>) {
    let mut btn = PinDriver::input(gpio0).expect("GPIO0 init failed");
    btn.set_pull(Pull::Up).expect("GPIO0 pullup failed");
    std::thread::Builder::new()
        .name("boot_btn".into())
        .stack_size(4096)
        .spawn(move || loop {
            if btn.is_low() {
                FreeRtos::delay_ms(50);
                if btn.is_low() {
                    let new_mode = toggle_mode();
                    let _ = nvs.set_u8("dual_mode", new_mode);
                    while btn.is_low() {
                        FreeRtos::delay_ms(20);
                    }
                }
            }
            FreeRtos::delay_ms(25);
        })
        .expect("Failed to spawn boot_btn thread");
}
EOF

# 4. Tu dong patch vao main.rs, card.rs, idf/mod.rs
python3 - << 'EOF'
import os
src_dir = "firmware/src"

idf_mod = os.path.join(src_dir, "idf", "mod.rs")
with open(idf_mod, "r", encoding="utf-8") as f:
    c = f.read()
if "pub mod dual_sim;" not in c:
    with open(idf_mod, "w", encoding="utf-8") as f:
        f.write("pub mod dual_sim;
" + c)

main_rs = os.path.join(src_dir, "main.rs")
with open(main_rs, "r", encoding="utf-8") as f:
    mc = f.read()
hook_init = """
    let nvs_dual = esp_idf_svc::nvs::EspNvs::new(nvs_default_partition.clone(), "dual_cfg", true).unwrap();
    let saved_dual_mode = nvs_dual.get_u8("dual_mode").unwrap_or(None).unwrap_or(0);
    crate::idf::dual_sim::init_onomondo_uicc(saved_dual_mode);
    crate::idf::dual_sim::spawn_boot_button_watcher(peripherals.pins.gpio0, nvs_dual);
"""
if "init_onomondo_uicc" not in mc and "let peripherals = Peripherals::take()?;" in mc:
    mc = mc.replace("let peripherals = Peripherals::take()?;", "let peripherals = Peripherals::take()?;\n" + hook_init, 1)
    with open(main_rs, "w", encoding="utf-8") as f:
        f.write(mc)

card_rs = os.path.join(src_dir, "card.rs")
with open(card_rs, "r", encoding="utf-8") as f:
    cc = f.read()
apdu_hook = """
        if let Some(mgmt_resp) = crate::idf::dual_sim::try_handle_mgmt_apdu(apdu) {
            return mgmt_resp;
        }
        if crate::idf::dual_sim::current_mode() == 1 {
            return crate::idf::dual_sim::transceive_onomondo(apdu);
        }
"""
if "try_handle_mgmt_apdu" not in cc:
    for sig in ["pub fn process_apdu(&mut self, apdu: &[u8]) -> Vec<u8> {", "fn process_apdu(&mut self, apdu: &[u8]) -> Vec<u8> {"]:
        if sig in cc:
            cc = cc.replace(sig, sig + "\n" + apdu_hook, 1)
            break
atr_hook = """
        if crate::idf::dual_sim::current_mode() == 1 {
            return crate::idf::dual_sim::get_onomondo_atr();
        }
"""
if "get_onomondo_atr" not in cc:
    for sig in ["pub fn atr(&self) -> Vec<u8> {", "fn atr(&self) -> Vec<u8> {"]:
        if sig in cc:
            cc = cc.replace(sig, sig + "\n" + atr_hook, 1)
            break
with open(card_rs, "w", encoding="utf-8") as f:
    f.write(cc)
EOF

# 5. Cau hinh build.rs & Bien dich
cd firmware
grep -q 'cc = ' Cargo.toml || echo 'cc = "1.0"' >> Cargo.toml
cat << 'EOF' > build.rs
use std::fs;
use std::path::Path;

fn main() {
    embuild::espidf::sysenv::output();
    let mut build = cc::Build::new();
    build
        .include("c_src")
        .include("../third_party/onomondo-uicc/include")
        .include("../third_party/onomondo-uicc/src/softsim")
        .define("CONFIG_USE_SYSTEM_HEAP", Some("1"))
        .flag_if_supported("-Wno-unused-parameter")
        .flag_if_supported("-Wno-sign-compare")
        .flag_if_supported("-Wno-missing-field-initializers")
        .file("c_src/uicc_port.c");

    let softsim_dir = Path::new("../third_party/onomondo-uicc/src/softsim");
    if let Ok(entries) = fs::read_dir(softsim_dir) {
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) == Some("c") {
                if path.file_name().and_then(|s| s.to_str()) != Some("main.c") {
                    build.file(&path);
                }
            }
        }
    }
    build.compile("onomondo_uicc");
    println!("cargo:rerun-if-changed=c_src");
    println!("cargo:rerun-if-changed=../third_party/onomondo-uicc/src/softsim");
}
EOF

cargo build --release
[ -f "./mkimage.sh" ] && chmod +x ./mkimage.sh && ./mkimage.sh

# 6. Gom file .bin & tao uicc_fs.bin
cd ../../..
mkdir -p out_bins
SPIFFS_GEN=$(find workspace/esp32-euicc/firmware/.embuild -name "spiffsgen.py" | head -n 1)
if [ -n "$SPIFFS_GEN" ]; then
    python3 "$SPIFFS_GEN" 0xB0000 workspace/esp32-euicc/third_party/onomondo-uicc/files out_bins/uicc_fs.bin
fi
find workspace/esp32-euicc -maxdepth 4 -name "*.bin" -exec cp {} out_bins/ \;
