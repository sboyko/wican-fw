#include "esp_log_wican.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <mbedtls/error.h>
#include <esp_core_dump.h>
#include <esp_ota_ops.h>
#include <esp_flash_encrypt.h>
#include <esp_secure_boot.h>
#include <esp_efuse_table.h>
#include <esp_mac.h>

#include "types.h"
#include "wican_settings.h"


/**
 * Uses appropriate logging for:
 *  esp_err_t
 *  mbedTLS (int codes)
 */
void wican_log_error(char* const buffer, int err_code, const wican_log_error_t err_type)
{
	static const int ERR_DESCRIPTION_MAX_SIZE = 30;

	if (err_type == ERR_ESP_TYPE) {
		const char* err_text = esp_err_to_name(err_code);
		if (err_text != NULL) {
			strlcpy(buffer + strlen(buffer), err_text, ERR_DESCRIPTION_MAX_SIZE);
		}
		sprintf(buffer + strlen(buffer), "_esp_%x", err_code);
	}
	else if (err_type == ERR_MBEDTLS_TYPE) {
		mbedtls_strerror(err_code, buffer + strlen(buffer), ERR_DESCRIPTION_MAX_SIZE);
		sprintf(buffer + strlen(buffer), "_mbed_%04x", err_code); // note that actually 'err_code' is negative
	}
}

// Factory profile: both signing digests must be usable, slot 2 revoked.
// Digest indices refer to key purposes, not physical eFuse block numbers.
static bool HasProtectedKeyBlock(esp_efuse_block_t block)
{
	return esp_efuse_get_key_dis_write(block)
		&& esp_efuse_get_keypurpose_dis_write(block);
}

static bool HasActiveBootDigest(esp_efuse_purpose_t purpose, unsigned index)
{
	esp_efuse_block_t block;
	if (esp_efuse_get_digest_revoke(index) ||
		!esp_efuse_find_purpose(purpose, &block) || block > EFUSE_BLK_KEY2 ||
		!HasProtectedKeyBlock(block) || esp_efuse_get_key_dis_read(block)) {
		return false;
	}

	// Check only public digests. A read error must not look like a valid key.
	uint8_t digest[32] = {0};
	if (esp_efuse_read_block(block, digest, 0, sizeof(digest) * 8) != ESP_OK) {
		return false;
	}
	for (size_t i = 0; i < sizeof(digest); ++i) {
		if (digest[i] != 0) {
			return true;
		}
	}
	return false;
}

static bool HasProtectedSecretKeys(void)
{
	esp_efuse_block_t xts;
	if (!esp_efuse_find_purpose(ESP_EFUSE_KEY_PURPOSE_XTS_AES_128_KEY, &xts) ||
		xts > EFUSE_BLK_KEY2 || !HasProtectedKeyBlock(xts) ||
		!esp_efuse_get_key_dis_read(xts)) {
		return false;
	}

	// NVS, STG and STC use fixed HMAC key IDs. Protected keys read as zero.
	for (esp_efuse_block_t block = EFUSE_BLK_KEY3; block <= EFUSE_BLK_KEY5; ++block) {
		if (esp_efuse_get_key_purpose(block) != ESP_EFUSE_KEY_PURPOSE_HMAC_UP ||
			!HasProtectedKeyBlock(block) || !esp_efuse_get_key_dis_read(block)) {
			return false;
		}
	}
	return true;
}

/**
 * Output:
 *  Security OK - WiC_(fv:v3.05,hv:v1.50{sec.1},mf:65435,mm:24354,a:56fe6c7765e2,w:agent002) 
 *  Security fails - WiC_(fv:v3.05,hv:v1.50{sb_dl_}{sec.1},mf:65435,mm:24354,a:56fe6c7765e2,w:agent002)
 *   where:
 *   sb_  secure boot not enabled
 *   fl_  flash encryption not in release mode
 *   dl_  download mode is enabled
 *   kd0_  SECURE_BOOT_DIGEST0 not set
 *   kd1_  SECURE_BOOT_DIGEST1 not set
 *   kr2_  Secure boot digest revocation bit not set
 *   ks_  Secret keys for HMAC not set
 *   nv_  NVS encryption fails
 */
void wican_device_information(char* buff, const size_t buff_size, const bool nvs_verify)
{
	int offset = 0;
	offset += sprintf(buff + offset, "WiC_(");

	const esp_partition_t* running = esp_ota_get_running_partition();
	esp_app_desc_t running_app_info;
	if (running && esp_ota_get_partition_description(running, &running_app_info) == ESP_OK) {
		offset += sprintf(buff + offset, "fv:%c.%c%c,",
			running_app_info.version[1], running_app_info.version[2], running_app_info.version[3]
		);

		offset += sprintf(buff + offset, "hv:%c.%c%c{",
			running_app_info.version[7], running_app_info.version[8], running_app_info.version[9]
		);

		// Security health check
		bool releaseMode = true;
		if (!esp_secure_boot_enabled()) {
			offset += sprintf(buff + offset, "sb_");
			releaseMode = false;
		}
		if (!esp_flash_encryption_cfg_verify_release_mode()) {
			offset += sprintf(buff + offset, "fl_");
			releaseMode = false;
		}
		if (!esp_efuse_read_field_bit(ESP_EFUSE_DIS_DOWNLOAD_MODE)) {
			offset += sprintf(buff + offset, "dl_");
			releaseMode = false;
		}
		if (!HasActiveBootDigest(ESP_EFUSE_KEY_PURPOSE_SECURE_BOOT_DIGEST0, 0)) {
			offset += sprintf(buff + offset, "kd0_");
			releaseMode = false;
		}
		if (!HasActiveBootDigest(ESP_EFUSE_KEY_PURPOSE_SECURE_BOOT_DIGEST1, 1)) {
			offset += sprintf(buff + offset, "kd1_");
			releaseMode = false;
		}
		if (!esp_efuse_get_digest_revoke(2)) {
			offset += sprintf(buff + offset, "kr2_");
			releaseMode = false;
		}
		if (!HasProtectedSecretKeys()) {
			offset += sprintf(buff + offset, "ks_");
			releaseMode = false;
		}
		if (nvs_verify) {
			if (!settings_enciphered()) {
				offset += sprintf(buff + offset, "nv_");
				releaseMode = false;
			}
		}

		if (!releaseMode) {
			offset += sprintf(buff + offset, "}{");
		}
		offset += sprintf(buff + offset, "sec.%d},", (int)esp_efuse_read_secure_version());
	}
	else {
		offset += sprintf(buff + offset, "fv:__,hv:__,");
	}

	multi_heap_info_t info = {0};
	heap_caps_get_info(&info, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); // internal RAM, memory capable to store data or to create new task
	// info.total_free_bytes;    // total currently free in all non-continues blocks
	// info.minimum_free_bytes;  // minimum free ever
	// info.largest_free_block;  // largest continues block to allocate big array

	offset += sprintf(buff + offset, "mf:%d,mm:%d,", info.total_free_bytes, info.minimum_free_bytes);

	char buffer[LEN_WS_UIN] = {0};
	ESP_ERROR_CHECK(esp_efuse_mac_get_default((uint8_t*)buffer));
	offset += sprintf(buff + offset, "a:%02x%02x%02x%02x%02x%02x",
			buffer[0], buffer[1], buffer[2],
			buffer[3], buffer[4], buffer[5]
	);

	// WEB Remote Customer (optional)
	buffer[0] = 0;
	settings_get_string(CFG_WS_UIN, buffer, sizeof(buffer));
	if (buffer[0] != 0) {
		offset += sprintf(buff + offset, ",w:%s", buffer);
	}

	strcat(buff, ")");
}

/**
 * Output:
 *  heap integrity check
 *  list of all tasksk with uxTaskGetStackHighWaterMark
 *  overall memory usage
 */
void wican_debug_mem_usage(
	bool (*send_to_host)(const char*, uint32_t, QueueHandle_t *q),
	QueueHandle_t *q
) {
	char buff[120];

	// First check the integrity of the heap, before any calls to malloc or get_info()
	const bool heap_ok = heap_caps_check_integrity_all(false);
	snprintf(buff, sizeof(buff), "Heap:integrity=%s\r", (heap_ok ? "Good" : "Broken"));
	send_to_host(buff, 0, q);

	if (!heap_ok) {
		return; // Won't touch the broken heap any further, so as not to trigger a Panic.
	}

#if ( CONFIG_FREERTOS_USE_TRACE_FACILITY == 1 )
	const UBaseType_t task_count = uxTaskGetNumberOfTasks() + 2; // gap to prevent thread racing
	TaskStatus_t *task_status_array = malloc(task_count * sizeof(TaskStatus_t));
	if (task_status_array != NULL) {
		const UBaseType_t actual_count = uxTaskGetSystemState(task_status_array, task_count, NULL);
		for (UBaseType_t i = 0; i < actual_count; ++i) {
			snprintf(buff, sizeof(buff), "Task:%s|state=%d|prio=%u|mark=%u\r",
				task_status_array[i].pcTaskName,
				task_status_array[i].eCurrentState,
				(unsigned int)task_status_array[i].uxCurrentPriority,
				(unsigned int)task_status_array[i].usStackHighWaterMark
			);
			send_to_host(buff, 0, q);
		}
		free(task_status_array);
	}
#endif

	multi_heap_info_t info = {0};
	heap_caps_get_info(&info, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); // internal RAM, memory capable to store data or to create new task

	snprintf(buff, sizeof(buff), "Memory:alloc=%zu|free=%zu|largest=%zu|min=%zu|bl_alloc=%zu|bl_free=%zu\r",
		info.total_allocated_bytes, info.total_free_bytes, info.largest_free_block, info.minimum_free_bytes,
		info.allocated_blocks, info.free_blocks
	);
	send_to_host(buff, 0, q);
}

void wican_debug_core_dump(
	bool (*send_to_host)(const char*, uint32_t, QueueHandle_t *q),
	QueueHandle_t *q
) {
	size_t addr = 0;
	size_t size = 0;

	// Checks whether the device was dropped prior to the current boot
	esp_err_t err = esp_core_dump_image_get(&addr, &size);
	if (err != ESP_OK) {
		return; // no core dump
	}

	ESP_LOGW("COREDUMP", "Core Dump Found! Address: 0x%x, size: %u bytes", addr, size);

	// Locate 'coredump' section in the Flash memory so it can be read in chunks
	const esp_partition_t *part = esp_partition_find_first(
		ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL);
	if (part == NULL) {
		return;
	}

	static const size_t CHUNK_SIZE = DEV_BUFFER_LENGTH*2;
	char* chunk_out = malloc(CHUNK_SIZE*2 + 1); // for '\0'
	if (chunk_out == NULL) {
		return;
	}

	const uint8_t *map_ptr;
	esp_partition_mmap_handle_t map_handle;
	const size_t elf_offset = addr - part->address; // usually exactly 20 bytes
	bool procesed = false;
	
	if (esp_partition_mmap(part, elf_offset, size, ESP_PARTITION_MMAP_DATA, (const void **)&map_ptr, &map_handle) == ESP_OK) {
		size_t offset = 0;
		for (; offset < size; offset += CHUNK_SIZE) {
			const size_t to_read = (size - offset > CHUNK_SIZE) ? CHUNK_SIZE : (size - offset);
			for (size_t i = 0; i < to_read; i++) {
				sprintf(chunk_out + i * 2, "%02X", map_ptr[offset + i]);
			}

			chunk_out[to_read * 2] = '\r';
			if (!send_to_host(chunk_out, to_read * 2 + 1, q)) {
				break;
			}
		}

		procesed = (offset >= size);
		esp_partition_munmap(map_handle);
	}

	free(chunk_out);

	if (procesed) {
		esp_core_dump_image_erase(); // Deletes the dump so that it doesn't get processed again
	}
}

void wican_debug_log_restart()
{
	// Checks whether the previous reboot was caused by a failure
	const esp_reset_reason_t reason = esp_reset_reason();
	const bool is_crash = (reason == ESP_RST_PANIC) // Guru Meditation Error (Load access fault, Stack overflow etc.)
			|| (reason == ESP_RST_INT_WDT)    // Зависание в прерывании (Interrupt Watchdog)
			|| (reason == ESP_RST_TASK_WDT)   // Зависание задачи (Task Watchdog)
			|| (reason == ESP_RST_WDT)        // Другой аппаратный Watchdog
			|| (reason == ESP_RST_BROWNOUT);  // Просадка напряжения питания

	if (is_crash) {
		const int32_t total_crashes = settings_get_int(CFG_CRASH_COUNTER);
		settings_set_int(CFG_CRASH_COUNTER, total_crashes + 1);
		settings_set_int(CFG_CRASH_REASON, (int32_t)reason);

		ESP_LOGE("CRASH", "Failure detected! Reason: %d, total failures: %d", reason, total_crashes);
	}
}

static const char* reset_reason_to_str(esp_reset_reason_t reason)
{
	switch (reason) {
		case ESP_RST_UNKNOWN:    return "UNKNOWN";
		case ESP_RST_POWERON:    return "POWERON";
		case ESP_RST_EXT:        return "EXT_PIN";
		case ESP_RST_SW:         return "SW_RESET";
		case ESP_RST_PANIC:      return "PANIC";
		case ESP_RST_INT_WDT:    return "INT_WDT";
		case ESP_RST_TASK_WDT:   return "TASK_WDT";
		case ESP_RST_WDT:        return "OTHER_WDT";
		case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
		case ESP_RST_BROWNOUT:   return "BROWNOUT";
		case ESP_RST_SDIO:       return "SDIO";
		case ESP_RST_USB:        return "USB";
		case ESP_RST_JTAG:       return "JTAG";
		case ESP_RST_EFUSE:      return "EFUSE";
		case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
		case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
		default:                 return "UNRECOGNIZED";
	}
}

/**
 * Output:
 *  Crash dump information
 */
void wican_debug_crash(
	bool (*send_to_host)(const char*, uint32_t, QueueHandle_t *q),
	QueueHandle_t *q
) {
	const int total_crashes = settings_get_int(CFG_CRASH_COUNTER);
	const esp_reset_reason_t restart_reason = esp_reset_reason();
	const esp_reset_reason_t last_crash_reason = (esp_reset_reason_t)settings_get_int(CFG_CRASH_REASON);

	char buff[100];
	snprintf(buff, sizeof(buff), "Crash:total=%d|last=%s|restart=%s\r",
		total_crashes, reset_reason_to_str(last_crash_reason), reset_reason_to_str(restart_reason)
	);
	send_to_host(buff, 0, q);
}

