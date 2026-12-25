# Распределение ключевых блоков eFuse
С учётом резервного RSA-ключа будут задействованы все шесть ключевых блоков ESP32-C3.

| Блок | Назначение | Источник | Защита чтения | Защита записи |
|---|---|---|---|---|
| `BLOCK_KEY0` | SECURE_BOOT_DIGEST0  (ожидаемое) | Bootloader | Нет | Да |
| `BLOCK_KEY1` | SECURE_BOOT_DIGEST1  (ожидаемое) | Bootloader | Нет | Да |
| `BLOCK_KEY2` | XTS_AES_128_KEY  (ожидаемое) | ESP32 | Да | Да |
| `BLOCK_KEY3` | HMAC_UP — NVS | ПК, индивидуальный | Да | Да |
| `BLOCK_KEY4` | HMAC_UP — команды STG | ПК, общий | Да | Да |
| `BLOCK_KEY5` | HMAC_UP — команды STC | ПК, общий | Да | Да |


# Подготовка к производству WiCAN

1. Сборка release-билда с использованием ключей:
  - <boot_signing_key> для SECURE_BOOT_DIGEST0 (Bootloader + App) + OTA
  - <boot_backup_key> для SECURE_BOOT_DIGEST1 (Bootloader)

Версия ПО
- ESP-IDF: 5.5.5
- esptool: 4.14.0

```bat
idf.py -B build_rel -D SDKCONFIG=sdkconfig.rel build
```

Проверка подписанного release-билда

```bat
# Bootloader. Должно быть ровно два валидных блока
python -m espsecure signature_info_v2 build_rel/bootloader/bootloader.bin

# Bootloader. Основной ключ
python -m espsecure verify_signature --version 2 --keyfile sign_local/production_keys/secure_boot_signing_key.pem build_rel/bootloader/bootloader.bin

# Bootloader. Резервный ключ
python -m espsecure verify_signature --version 2 --keyfile sign_local/production_keys/secure_boot_backup_key.pem build_rel/bootloader/bootloader.bin

# Application. Должен быть ровно один валидный блок
python -m espsecure signature_info_v2 build_rel/wican-fw-usb_v311_hv150.bin

# Application. Основной и единственный ключ
python -m espsecure verify_signature --version 2 --keyfile sign_local/production_keys/secure_boot_signing_key.pem build_rel/wican-fw-usb_v311_hv150.bin
```

2. Предварительная проверка производственного комплекта

| Проверка | Ожидаемый результат |
|---|---|
| Версия ESP-IDF | 5.5.5 |
| Версия esptool | 4.14.0 |
| Наличие всех файлов из `flash_args` | Да |
| SHA-256 файлов прошивки | Совпадает с утверждённым комплектом |
| Подпись Bootloader | Два ожидаемых RSA-ключа |
| Подпись App | Основной RSA-ключ |
| Размер HMAC4 и HMAC5 | По 32 байта |
| HMAC4 и HMAC5 | Различаются |
| Соответствие ключей `KeySetID` | Подтверждено |
| Доступность журналов для записи | Да |
| Корректность `wican_settings.ini` | Подтверждена |


Контроль содержимого файла `flash_args`

| Проверка | Ожидаемое значение |
|---|---|
| Bootloader | `0x0` |
| Partition Table | `0xC000` |
| OTA Data Initial | `0xD000` |
| Application | `0x20000` |
| Размер подписанного Bootloader | ≤ `0xC000` |
| Размер подписанного App | ≤ `0x1C0000` |
| SHA-256 самого `flash_args` | Совпадает с утверждённым |


# Организация производства wiCan

№ (Исполнитель)	Операция

1. (Оператор)	Подключение нового адаптера к USB в режиме boot

2. (ПК)	Чтение MAC, ревизии чипа и состояния eFuse
```bat
REM получение MAC адреса
esptool.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> --after no_reset flash_id

espefuse.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> summary --format json --file production/logs/<MAC_без_двоеточий>_efuse_before.json
esptool.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> --after no_reset flash_id > production/logs/<MAC_без_двоеточий>_flash_id.txt
espefuse.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> check_error
```

Проверяемые значения

| Параметр | Ожидаемое состояние нового ESP32-C3 |
|---|---|
| Chip | ESP32-C3 |
| Chip Revision | ≥ 0.3 |
| Flash Size | 4 MiB |
| MAC | Корректный, отсутствует среди всех производственных изделий |
| `SECURE_BOOT_EN` | 0 |
| `SPI_BOOT_CRYPT_CNT` | 0 |
| `DIS_DOWNLOAD_MODE` | 0 |
| `SECURE_BOOT_KEY_REVOKE0` | 0 |
| `SECURE_BOOT_KEY_REVOKE1` | 0 |
| `SECURE_BOOT_KEY_REVOKE2` | 0 |
| `BLOCK_KEY0..5` | Свободны |
| `KEY_PURPOSE_0..5` | USER |
| `RD_DIS` для ключевых блоков | 0 |
| Защита записи ключевых блоков и их назначений | Отсутствует |
| `SECURE_VERSION` | 0 |
| Возможность изменения `RD_DIS` | Разрешена |
| Ошибки кодирования eFuse | Отсутствуют |
| `ENABLE_SECURITY_DOWNLOAD` | 0 |
| Возможность изменения `SECURE_BOOT_EN` | Разрешена |
| Возможность изменения `SPI_BOOT_CRYPT_CNT` | Разрешена |
| Возможность изменения `SECURE_BOOT_KEY_REVOKE0..2` | Разрешена |
| Возможность изменения `DIS_DOWNLOAD_MODE` | Разрешена |
| Возможность изменения `SECURE_VERSION` | Разрешена |
| Возможность изменения `DIS_DOWNLOAD_MANUAL_ENCRYPT` | Разрешена |
| Возможность изменения `DIS_DOWNLOAD_ICACHE` | Разрешена |
| Возможность изменения `DIS_PAD_JTAG` | Разрешена |
| Возможность изменения `DIS_USB_JTAG` | Разрешена |
| Возможность изменения `DIS_DIRECT_BOOT` | Разрешена |

При несовпадении хотя бы одного проверяемого параметра дальнейшие операции запрещены.
Если все параметры в допуске, `provision_status = STARTED` иначе `provision_status = QUARANTINE`.
Каждое изменение `provision_status` немедленно записывается в производственный журнал с принудительным сохранением на диск до перехода к следующей операции.

3. (ПК)	Полная очистка flash в диапазоне 0x000000..0x3FFFFF (4 MiB)
```bat
esptool.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> --after no_reset erase_flash
```
Если выполнилось `provision_status = EFUSE_PENDING` иначе `provision_status = FAIL`.

4. (ПК)	Запись HMAC через espefuse.py в BLOCK_KEY3 для NVS, в BLOCK_KEY4 для wican_commands, в BLOCK_KEY5 для wican_commands_init, включающая:
      - Генерацию случайного 256-битного HMAC-ключа в файл (уникальное имя, ограниченный доступ, удаление после вызова команды при любом исходе)
	   <temp_key3_<MAC_без_двоеточий>_<UUID>>
      - Запись HMAC через espefuse.py
```bat
espefuse.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> --do-not-confirm burn_key ^
  BLOCK_KEY3 <temp_key3_<MAC_без_двоеточий>_<UUID>> HMAC_UP ^
  BLOCK_KEY4 <hmac_BLOCK_KEY4> HMAC_UP ^
  BLOCK_KEY5 <hmac_BLOCK_KEY5> HMAC_UP
```
      - Удаление файла случайного ключа
       <temp_key3_<MAC_без_двоеточий>_<UUID>>

5. (ПК)	Проверка всех записанных eFuse, включающая:
      - Проверка доступности BLOCK_KEY0 для чтения и записи
      - Проверка доступности BLOCK_KEY1 для чтения и записи
      - Проверка доступности BLOCK_KEY2 для чтения и записи
      - Проверка назначения BLOCK_KEY3 и защиты от чтения и записи
      - Проверка назначения BLOCK_KEY4 и защиты от чтения и записи
      - Проверка назначения BLOCK_KEY5 и защиты от чтения и записи

```bat
espefuse.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> summary --format json --file production/logs/<MAC_без_двоеточий>_efuse_after.json
espefuse.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> check_error
```

Проверить свойства BLOCK_KEY3..BLOCK_KEY5 по таблице

| Параметр | Ожидаемое состояние |
|---|---|
| `KEY_PURPOSE_N` | `HMAC_UP` |
| Чтение ключевого блока | Запрещено |
| Запись ключевого блока | Запрещена |
| Изменение `KEY_PURPOSE_N` | Запрещено |
| Ошибки кодирования | Отсутствуют |

Также проверить
- KEY0–KEY2 по-прежнему пусты.
- KEY_PURPOSE_0..2 = USER.
- Возможность изменения RD_DIS сохранена.
- MAC совпадает с первоначально прочитанным.
- Системные eFuse, необходимые для первого запуска, не изменились

Если выполнилось `provision_status = EFUSE_OK` иначе `provision_status = QUARANTINE`.

6. (ПК)	Запись подписанной release-прошивки
```bat
pushd build_rel
esptool.py --chip esp32c3 -b <BAUD_RATE> -p <COM_NUM> --before default_reset --after no_reset write_flash "@flash_args"
REM сохранить код возврата esptool.py
popd
```

Если выполнилось `provision_status = PROVISIONED` иначе `provision_status = QUARANTINE`.

7. (ПК)	Предварительная регистрация результатов тестирования в файл 'production/provision_log.csv'
```csv
Date,Time,MAC,ChipRevision,OptionalUniqueID,FW,HW,KeySetID,HMAC3,HMAC4,HMAC5,FlashWrite,Status
2026-12-23,19:15:32,AABBCCDDEEFF,0.4,0123456789ABCDEF,311,150,01,OK,OK,OK,OK,<provision_status>
```

Если `provision_status != PROVISIONED`
- выполнить дополнительную запись в production/provision_error.csv
```csv
Date,Time,MAC,Stage,Status,ErrorCode,ErrorDescription
```
- завершить процедуру подготовки текущего адаптера

Если `provision_status == PROVISIONED`
- установить `verify_status = BOOT_PENDING`
  Каждое изменение `verify_status` немедленно записывается в производственный журнал с принудительным сохранением на диск до перехода к следующей операции.
- продолжить выполнение процедуры

## Переподключение адаптера к USB без режима boot

8. (ESP32)	Первый запуск release-прошивки.
- Проверка подписей Bootloader и App.
- Подготовка двух дайджестов Secure Boot.
- Отзыв неиспользуемого DIGEST2.
- Генерация индивидуального Flash Encryption Key.
- Фиксация настроек защиты в eFuse.
- Шифрование соответствующих областей Flash.
- Активация Flash Encryption.
- Автоматическая перезагрузка.
- Запуск приложения и завершение настройки защитных механизмов.

## Через 5 секунд после переподключения

9. (ПК через UART)	Ожидание готовности устройства с повторением 1 раз в секунду и общим таймаутом 90 секунд

Открытие UART выполняется без аппаратного сброса, однократное открытие COM-порта на весь период ожидания.

Во время первого запуска запрещается отключать питание, выполнять аппаратный сброс и переключать устройство в режим загрузки. 
При превышении таймаута 90 секунд устройство получает статус QUARANTINE. 
Питание сохраняется до принятия решения оператором.

Ожидание готовности выполняется командой
```bat
MfcGuardantAdmin -ping_stc 90
REM Выполняем CMD_PING для BLOCK_KEY5 каждую секунду в течение не более 90 секунд
REM Ждем ответа "OK", как только получаем, значит связь есть
```

При отсутствии ответа на CMD_PING следующая попытка выполняется в новой защищённой сессии со сбросом предыдущего контекста. COM-порт остаётся открытым.
Если выполнилось `verify_status = BOOT_OK` иначе `verify_status = QUARANTINE`.

10. (ПК через UART)	Проверка состояния защитных механизмов
```bat
MfcGuardantAdmin -read_info > <MAC_без_двоеточий>_wican_boot.txt
```

`MfcGuardantAdmin -read_info` вызывает защищённую команду CMD_DEBUG_MEMORY для BLOCK_KEY5 с level = 0.
Перед началом каждой независимой защищённой сессии `MfcGuardantAdmin` выполняет сброс предыдущего контекста посредством предусмотренной протоколом пустой команды.

Критерии корректного состояния защитных механизмов

| Параметр | Ожидаемое состояние | Признак ошибки |
|---|---|---|
| Secure Boot | Enabled | `sb_` |
| Flash Encryption | Release | `fl_` |
| ROM Download Mode | Disabled | `dl_` |
| Digest 0 | Active | `kd0_` |
| Digest 1 | Active | `kd1_` |
| Digest 2 | Revoked | `kr2_` |
| Защита секретных ключей | Enabled | `ks_` |
| Контрольная строка NVS | Valid | `nv_` |
| Secure Version | 1 | Отличается от `sec.1` |
| MAC | Совпадает с исходным | Несовпадение |
| FW | 3.11 | Несовпадение |
| HW | 1.50 | Несовпадение |

Критерии корректного выполнения 
- проверка строки `WiC_ ..` по полям таблицы, нет ни одного признака ошибки
- последняя строка файла
```txt
OK
```

Если выполнилось `verify_status = SECURITY_OK` иначе `verify_status = QUARANTINE`.

11. (MFC-утилита)	Инициализация настроек через -init_settings
```bat
MfcGuardantAdmin -init_settings wican_settings.ini
REM Ждем ответа "OK"
```

`MfcGuardantAdmin -init_settings` вызывает защищённые команды CMD_SETTING_SET для BLOCK_KEY5.
После записи всех настроек автоматически вызывается CMD_RESTART (корректный перезапуск).
Перед началом каждой независимой защищённой сессии `MfcGuardantAdmin` выполняет сброс предыдущего контекста посредством предусмотренной протоколом пустой команды.

Требования к wican_settings.ini
```txt
"wic_hsi" = "7"
"ap_ch" = "6"
"ap_proto" = "0"
"ap_port" = "3333"
"uart_baud" = "921600"

"wic_pass" = <строка пароля, длина 6..16 ASCII-символов>
"ble_pass" = <десятичное число 1..999999 записанное строкой>
"ap_pass" = <десятичное число 1000001..4294967295 записанное строкой>
"ap_ip" = "192.168.80.1"
"gps_sett" = "9600_0_8_0"
"gps_init" = "$PMTK220,1000$PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0"
```

Если выполнилось `verify_status = CONFIGURED` иначе `verify_status = FAIL`.

После успешного выполнения команды выдерживается пауза 3 секунды.
Затем выполняется ожидание готовности адаптера с общим таймаутом 15 секунд.
Проверка сохранности настроек выполняется только после подтверждения повторного запуска адаптера.

Ожидание готовности выполняется командой
```bat
REM Пауза на 3 секунды
timeout /t 3 /nobreak >nul

MfcGuardantAdmin -ping_stc 15
REM Выполняем CMD_PING для BLOCK_KEY5 каждую секунду в течение не более 15 секунд
REM Ждем ответа "OK", как только получаем, значит связь есть
```

Если истек таймаут 15 секунд, тогда `verify_status = FAIL`.

12. (MFC-утилита)	Проверка сохранности настроек
```bat
MfcGuardantAdmin -verify_settings wican_settings.ini > <MAC_без_двоеточий>_wican_configured.txt
MfcGuardantAdmin -read_debug > <MAC_без_двоеточий>_wican_debug.txt
```

`MfcGuardantAdmin -verify_settings` вызывает защищённые команды CMD_SETTING_GET для BLOCK_KEY4 (с использованием пароля).
`MfcGuardantAdmin -read_debug` вызывает защищённую команду CMD_DEBUG_MEMORY для BLOCK_KEY4 (с использованием пароля) c level = 1.
Перед началом каждой независимой защищённой сессии `MfcGuardantAdmin` выполняет сброс предыдущего контекста посредством предусмотренной протоколом пустой команды.

Критерии корректного выполнения
- последняя непустая строка каждого из двух файлов
```txt
OK
```
- Файл <MAC_без_двоеточий>_wican_debug.txt содержит строку
```txt
Crash:total=0|last=UNKNOWN|restart=SW_RESET
```

Если выполнилось `verify_status = SETTINGS_OK` иначе `verify_status = FAIL`.

13. (Стенд)	Тестирование UART, BLE, Wi-Fi, TCP, CAN

Выполняемые проверки

| Интерфейс | Предлагаемый тест |
|---|---|
| UART | Обмен командами на 921600 бод |
| BLE | Подключение, двусторонний обмен, отключение |
| Wi-Fi | Подключение к AP, получение IP |
| TCP | Установка соединения, двусторонний обмен |
| CAN | Передача и приём через внешний CAN-узел |
| Переключение интерфейсов | Последовательная активация разных каналов |
| Перезагрузка | Повторный запуск и проверка настроек |

Если выполнилось `verify_status = PASS` иначе `verify_status = FAIL`

14. (ПК)	Регистрация результатов тестирования в файл 'production/verification_log.csv'
```csv
Date,Time,MAC,SecureBoot,FlashEncryption,ROMDisabled,Digest0,Digest1,Digest2Revoked,SecretKeys,SecureVersion,NVS,Settings,CrashCount,UART,BLE,WiFi,TCP,CAN,InterfaceSwitch,Reboot,Result
2026-12-23,19:16:25,AABBCCDDEEFF,OK,OK,OK,OK,OK,OK,OK,1,OK,OK,0,OK,OK,OK,OK,OK,OK,OK,PASS
```

Если `verify_status != PASS` тогда дополнительно делать запись в файл 'production/verification_error.csv'
```csv
Date,Time,MAC,Stage,Status,ErrorCode,ErrorDescription
```

# Обработка ошибок выполнения процедуры ввода в эксплуатацию

- Любой ненулевой код возврата esptool.py, espefuse.py или MfcGuardantAdmin останавливает выполнение дальнейших технологических операций. 
  Устанавливается соответствующий текущему этапу статус ошибки и выполняется обязательная регистрация результата в производственных журналах.
  Код возврата каждой команды проверяется непосредственно после её завершения.
- Повторная запись уже запрограммированных блоков запрещена.
- Использование `--force-write-always` запрещено.
- При неопределённом состоянии eFuse изделие получает `QUARANTINE`.
- Решение о продолжении принимается после проверки состояния устройства и производственного журнала.
- Любое несовпадение ожидаемого состояния защитных механизмов, MAC, FW или HW приводит к присвоению статуса QUARANTINE.
- Любой непройденный или пропущенный обязательный функциональный тест исключает присвоение статуса PASS. 
- Успешное завершение MFC-утилиты требует нулевого кода возврата, корректного содержимого ответа и завершающей строки OK.
- При получении `FAIL` или `QUARANTINE` дальнейшие технологические операции прекращаются, но регистрация результатов обязательно выполняется.

# Формат командной строки MfcGuardantAdmin

| Команда | Аргумент | Результат при успехе |
|---|---|---|
| `-ping_stc` | Целое число | `OK` |
| `-read_info` | Нет | `WiC_(...)\rOK` |
| `-read_debug` | Нет | `text1\rtext2\rtext3\rOK` |
| `-init_settings` | Имя INI-файла | `OK` |
| `-verify_settings` | Имя INI-файла | `OK` |
| Без параметров | — | Обычный запуск GUI |

При любой ошибке возвращается текст ошибки без завершающего OK и ненулевой код завершения.

