#include "esp_log_wican.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <mbedtls/error.h>
#include <esp_partition.h>
#include <esp_core_dump.h>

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

/**
 * Output:
 *  list of all tasksk with uxTaskGetStackHighWaterMark
 *  overall memory usage
 *  heap integrity check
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
	
	if (esp_partition_mmap(part, elf_offset, size, ESP_PARTITION_MMAP_DATA, (const void **)&map_ptr, &map_handle) == ESP_OK) {
		for (size_t offset = 0; offset < size; offset += CHUNK_SIZE) {
			const size_t to_read = (size - offset > CHUNK_SIZE) ? CHUNK_SIZE : (size - offset);
			for (size_t i = 0; i < to_read; i++) {
				sprintf(chunk_out + i * 2, "%02X", map_ptr[offset + i]);
			}

			chunk_out[to_read * 2] = '\r';
			if (!send_to_host(chunk_out, to_read * 2 + 1, q)) {
				esp_partition_munmap(map_handle);
				free(chunk_out);
				return; // Keep the dump for a later retry.
			}
		}

		esp_partition_munmap(map_handle);
	}

	free(chunk_out);

	// Deletes the dump so that it doesn't get processed again
	esp_core_dump_image_erase();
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

