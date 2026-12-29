#Requires -Version 7.4

<#
.SYNOPSIS
    Проверяет утверждённый комплект WiCAN и готовит один ESP32-C3.
.DESCRIPTION
    Запускать в окружении ESP-IDF 5.5.5. По умолчанию проверяет только комплект.
    Имя приложения и версии FW/HW берутся из PROJECT_PREF и PROJECT_VER в корневом CMakeLists.txt.
    Сборка, подписание и утверждение эталонов выполняются отдельно.
    Для записи вручную переведите адаптер в BOOT. Автосброс через DTR/RTS не используется.
    Для записи нужен единственный подключённый адаптер. MfcGuardant должна выбирать его сама.
    Утилита реализует -ping_stc <секунды> с одним открытием порта, без сброса, с повторами
    в новых сессиях. -verify_settings сверяет все записи INI, -read_debug получает пароль
    из конфигурации утилиты. Вывод должен завершаться отдельной строкой OK.
    Скрипт сохраняет только диагностические строки и подтверждения, без значений из INI.
    Не отключайте питание при первом запуске даже при ошибке связи.
    Реализовано:
    - Проверка ESP-IDF, esptool, SHA-256, подписей RSA, flash_args и INI.
    - Проверка исходного состояния eFuse и уникальности MAC.
    - Стирание Flash и запись KEY3–KEY5 только для пустого комплекта блоков.
    - Для трёх защищённых HMAC_UP пропуск записи с предупреждением и отметкой REUSED.
    - Проверка записанных eFuse и прошивка release-билда.
    - Первый запуск, проверка защиты, инициализация и проверка настроек.
    - Диагностика перезагрузки.
    - Все четыре CSV-журнала и дополнительный журнал переходов состояний.
    - Обработка FAIL и QUARANTINE.
    Команды и исходный вывод при сбое направляются в stderr, отдельно от JSON и CSV.
    Вывод утилит может содержать конфиденциальные данные. Защищайте записи консоли.
    Перед необратимыми операциями скрипт запросит подтверждение прочитанного MAC.
.PARAMETER Kit
    Каталог с build_rel, primary.pem, backup.pem (открытые ключи), hmac4.bin, hmac5.bin,
    wican_settings.ini и MfcGuardant.exe. Хранить вне Git с ограниченным доступом.

    primary.pem и backup.pem нужно извлечь из существующих приватных RSA-ключей, которыми подписана прошивка.
    Команды:
    python -m espsecure extract_public_key --version 2 --keyfile sign_local/production_keys/secure_boot_signing_key.pem C:\WProd\Kit\primary.pem
	python -m espsecure extract_public_key --version 2 --keyfile sign_local/production_keys/secure_boot_backup_key.pem C:\WProd\Kit\backup.pem
.PARAMETER KeySetId
    Идентификатор утверждённого набора ключей, например 01.
.PARAMETER Manifest
    Доверенный JSON из отдельного хранилища только для чтения.
.PARAMETER ExportCandidate
    Возвращает проект JSON для независимой сверки и утверждения на эталонной машине.
    Не подключается к устройству. Не подменяйте этим действием проверку утверждённого комплекта.
.PARAMETER Program
    Разрешает стирание flash и необратимую запись eFuse после подтверждения MAC.
.PARAMETER Port
    Порт CH343, например COM7. Для проверок без устройства не нужен.
.PARAMETER BaudRate
    Скорость write_flash. До него используем не более 115200 бод для совместимости с ROM.
.PARAMETER Journal
    Постоянный каталог журналов всех партий с ограниченным доступом. По умолчанию каталог скрипта.
    Для общего контроля MAC на нескольких станциях используйте один каталог с блокировкой файлов.
    Одновременно выполняется один проход. Не включайте журналы в коммиты Git.
.PARAMETER Python
    Интерпретатор Python из активированного окружения ESP-IDF.
.EXAMPLE
    Формирование проекта эталонного манифеста
    ./production/Invoke-WiCanProvision.ps1 -Kit C:\WProd\Kit -KeySetId 01 -ExportCandidate > C:\WProd\Review\candidate.json
.EXAMPLE
    Проверка комплекта без подключения адаптера
    ./production/Invoke-WiCanProvision.ps1 -Kit C:\WProd\Kit -KeySetId 01 -Manifest C:\WProd\Approved\v312.json -Journal C:\WProd\Journal
.EXAMPLE
    Производственное программирование
    ./production/Invoke-WiCanProvision.ps1 -Kit C:\WProd\Kit -KeySetId 01 -Manifest C:\WProd\Approved\v312.json -Journal C:\WProd\Journal -Program -Port COM3 -BaudRate 460800
.NOTES
    Семь проверок стенда подтверждает оператор. Обязательные команды MFC-утилиты и формат INI см. scheme.md.
    В каталоге Kit нужны только доверенные файлы. Подкаталог build_rel сохраняет пути ESP-IDF.
    INI в UTF-8: пары имя=значение или секции [SettingNN] с полями name, value, decimal.
    Допускаются пропуски номеров. Помимо 11 обязательных параметров допустимы wic_name,
    sta_ssid, sta_pass, ws_addr, ws_uin. Исходный INI передаётся MFC без преобразования.
    Подтверждение на стенде выполняется вводом OK после каждой фактической проверки.
    После сбоя не запускайте повторную запись. Сначала сверьте transitions.csv и состояние устройства.
    Коды выхода процесса pwsh -File: 0 — успех, 1 — ошибка, 2 — карантин.
#>
[CmdletBinding(DefaultParameterSetName = 'Check')]
param (
    [Parameter(Mandatory)]
    [string]$Kit,

    [Parameter(Mandatory)]
    [ValidatePattern('^[a-zA-Z0-9][a-zA-Z0-9_-]{0,31}$')]
    [string]$KeySetId,

    [Parameter(Mandatory, ParameterSetName = 'Check')]
    [Parameter(Mandatory, ParameterSetName = 'Program')]
    [string]$Manifest,

    [Parameter(Mandatory, ParameterSetName = 'Candidate')]
    [switch]$ExportCandidate,

    [Parameter(Mandatory, ParameterSetName = 'Program')]
    [switch]$Program,

    [Parameter(Mandatory, ParameterSetName = 'Program')]
    [ValidatePattern('^COM[1-9][0-9]*$')]
    [string]$Port,

    [ValidateRange(9600, 3000000)]
    [int]$BaudRate = 921600,

    [string]$Journal = $PSScriptRoot,
    [string]$Python = 'python'
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
$script:Stage = 'Preflight'
$script:Code = 'CHECK'
$script:Mac = ''
$script:Phase = 'provision'
$script:Failure = 'FAIL'
$script:RunId = [guid]::NewGuid().ToString('N')
$Utf8 = [Text.UTF8Encoding]::new($false)
$Images = [ordered]@{
    'bootloader/bootloader.bin' = 0
    'partition_table/partition-table.bin' = 0xC000
    'ota_data_initial.bin' = 0xD000
}
$Tests = [ordered]@{
    UART = 'UART 921600, обмен командами'
    BLE = 'BLE, подключение, двусторонний обмен и отключение'
    WiFi = 'Подключение к AP, получение IP'
    TCP = 'TCP 3333, соединение и двусторонний обмен'
    CAN = 'Передача и приём через внешний CAN-узел'
    InterfaceSwitch = 'Последовательное переключение интерфейсов'
    Reboot = 'Повторный запуск и проверка настроек'
}
$Security = @(
    'SecureBoot', 'FlashEncryption', 'ROMDisabled', 'Digest0', 'Digest1',
    'Digest2Revoked', 'SecretKeys', 'SecureVersion', 'NVS'
)
$ErrorFields = 'Date,Time,MAC,Stage,Status,ErrorCode,ErrorDescription'
$Headers = [ordered]@{
    provision_log = 'Date,Time,MAC,ChipRevision,OptionalUniqueID,FW,HW,KeySetID,' +
        'HMAC3,HMAC4,HMAC5,FlashWrite,Status'
    verification_log = (@('Date', 'Time', 'MAC') + $Security + @('Settings', 'CrashCount') +
        @($Tests.Keys) + 'Result') -join ','
    provision_error = $ErrorFields
    verification_error = $ErrorFields
    transitions = 'Date,Time,MAC,RunID,Phase,Stage,Status'
}

function Get-ProjectBuild {
    [CmdletBinding()]
    [OutputType([pscustomobject])]
    param ()

    # Читаем только литеральные set(...) из корневого CMakeLists.txt без запуска сборки.
    $path = Join-Path (Split-Path -Parent $PSScriptRoot) 'CMakeLists.txt'
    $fields = @{}
    foreach ($line in [IO.File]::ReadLines($path)) {
        if ($line -cnotmatch '^\s*(?i:set)\s*\(\s*(PROJECT_PREF|PROJECT_VER)\b(.*)$') {
            continue
        }
        $name = $Matches[1]
        $tail = $Matches[2]
        if ($fields.ContainsKey($name) -or $tail -cnotmatch '^\s+("?)([a-zA-Z0-9_.-]+)\1\s*\)\s*(?:#.*)?$') {
            throw "CMakeLists.txt: требуется одно однозначное определение $name."
        }
        $fields[$name] = $Matches[2]
    }
    if (-not $fields.ContainsKey('PROJECT_PREF')) {
        throw 'CMakeLists.txt: не задан PROJECT_PREF.'
    }
    if ($fields['PROJECT_VER'] -cnotmatch '^v([0-9]{3})_hv([0-9]{3})$') {
        throw 'CMakeLists.txt: ожидается PROJECT_VER формата vNNN_hvNNN.'
    }

    [pscustomobject]@{
        FileName = '{0}_{1}.bin' -f $fields.PROJECT_PREF, $fields.PROJECT_VER
        FW = $Matches[1]
        HW = $Matches[2]
    }
}

function Invoke-Tool {
    [CmdletBinding()]
    [OutputType([string])]
    param (
        [string]$File,
        [string[]]$Arguments,
        [int]$Seconds = 120,
        [string]$Directory = $Kit,
        [string]$CheckName,
        [switch]$RequireOk
    )

    # Не передаём аргументы командной оболочке и не выводим дампы утилит в журнал ошибок.
    $process = [Diagnostics.Process]::new()
    $start = $process.StartInfo
    $start.FileName = $File
    $start.WorkingDirectory = $Directory
    $start.UseShellExecute = $false
    # idf.py импортирует модули из собственного каталога tools. Для -m исключаем каталог комплекта.
    if ($Arguments[0] -eq '-m') {
        $start.Environment['PYTHONSAFEPATH'] = '1'
    } elseif ($CheckName -eq 'idf.py --version') {
        $null = $start.Environment.Remove('PYTHONSAFEPATH')
    }
    $operation = if ($CheckName) { $CheckName } else { $Stage }
    if ($File -eq $Python) {
        $start.Environment['PYTHONIOENCODING'] = 'utf-8'
        $start.Environment['PYTHONUNBUFFERED'] = '1'
        $start.StandardOutputEncoding = $Utf8
        $start.StandardErrorEncoding = $Utf8
    }
    $start.RedirectStandardOutput = $true
    $start.RedirectStandardError = $true
    foreach ($item in $Arguments) {
        $start.ArgumentList.Add($item)
    }
    # Форматируем только копию для консоли. Процесс получает исходный ArgumentList.
    $command = foreach ($part in (@($File) + $Arguments)) {
        if ($part -cmatch '^[a-zA-Z0-9_./:\\-]+$') {
            $part
        } else {
            "'" + $part.Replace("'", "''") + "'"
        }
    }
    [Console]::Error.WriteLine("[$Stage] $Directory> & $($command -join ' ')")
    try {
        $null = $process.Start()
        $output = $process.StandardOutput.ReadToEndAsync()
        $errors = $process.StandardError.ReadToEndAsync()
        $timedOut = -not $process.WaitForExit($Seconds * 1000)
        if ($timedOut) {
            $process.Kill($true)
            $process.WaitForExit()
            $script:Code = 'TIMEOUT'
        }
        $stdout = $output.GetAwaiter().GetResult()
        $stderr = $errors.GetAwaiter().GetResult()
        $missingOk = $RequireOk -and $stdout -cnotmatch '(?:^|[\r\n])\s*OK\s*\z'
        if ($timedOut -or $process.ExitCode -ne 0 -or $missingOk) {
            # esptool может печатать причину ошибки в stdout. В CSV оставляем только краткое описание.
            if ($stdout.Length -gt 0) {
                [Console]::Error.WriteLine('--- stdout ---')
                [Console]::Error.WriteLine($stdout)
            }
            if ($stderr.Length -gt 0) {
                [Console]::Error.WriteLine('--- stderr ---')
                [Console]::Error.WriteLine($stderr)
            }
            if ($timedOut) {
                throw "Истекло время выполнения на этапе $operation."
            }
            if ($process.ExitCode -eq 0) {
                throw "Нет завершающей строки OK на этапе $Stage."
            }
            $script:Code = [string]$process.ExitCode
            $message = "$operation, код $Code."
            if ($CheckName) {
                $diagnostic = "$stderr`n$stdout"
                if ($diagnostic -match "No module named '?([a-zA-Z0-9_.]+)") {
                    $message += " Не найден модуль $($Matches[1])."
                }
                if ($Arguments[1] -eq 'espsecure') {
                    $message += ' Проверьте подпись образа и соответствие открытого ключа.'
                } else {
                    $message += " Проверьте окружение ESP-IDF и Python ($File)."
                }
            }
            throw $message
        }
        return $stdout
    } finally {
        $process.Dispose()
    }
}

function Add-JournalLine {
    [CmdletBinding()]
    param ([string]$Name, [string]$Line)

    $file = Join-Path $Journal "$Name.csv"
    $stream = [IO.File]::Open($file, 'Append', 'Write', 'Read')
    try {
        $bytes = $Utf8.GetBytes($Line + [Environment]::NewLine)
        $stream.Write($bytes, 0, $bytes.Length)
        $stream.Flush($true)
    } finally {
        $stream.Dispose()
    }
}

function Initialize-Journal {
    [CmdletBinding()]
    param ()

    foreach ($name in $Headers.Keys) {
        $path = Join-Path $Journal "$name.csv"
        if (-not [IO.File]::Exists($path) -or ([IO.FileInfo]$path).Length -eq 0) {
            Add-JournalLine -Name $name -Line $Headers[$name]
        } else {
            $header = Get-Content -LiteralPath $path -TotalCount 1
            if ($header -cne $Headers[$name]) {
                throw "Неверный заголовок $name.csv"
            }
            $file = [IO.File]::Open($path, 'Open', 'ReadWrite', 'Read')
            try {
                $file.Position = $file.Length - 1
                if ($file.ReadByte() -ne 10) {
                    throw "Незавершённая запись в $name.csv"
                }
            } finally {
                $file.Dispose()
            }
        }
    }
    $probe = Join-Path $Logs "$RunId.tmp"
    [IO.File]::WriteAllText($probe, 'test')
    [IO.File]::Delete($probe)
}

function Write-Record {
    [CmdletBinding()]
    param ([string]$Name, [System.Collections.IDictionary]$Values)

    $now = Get-Date
    $row = [ordered]@{ Date = $now.ToString('yyyy-MM-dd'); Time = $now.ToString('HH:mm:ss'); MAC = $Mac }
    foreach ($key in $Values.Keys) {
        $row[$key] = $Values[$key]
    }
    if (($row.Keys -join ',') -cne $Headers[$Name]) {
        throw "Нарушена структура $Name.csv"
    }
    $csv = [pscustomobject]$row | ConvertTo-Csv -NoTypeInformation -UseQuotes AsNeeded
    Add-JournalLine -Name $Name -Line $csv[1]
}

function Set-StationStatus {
    [CmdletBinding()]
    param ([string]$Status)

    Write-Record -Name transitions -Values ([ordered]@{
        RunID = $RunId
        Phase = $Phase
        Stage = $Stage
        Status = $Status
    })
    Write-Host "$Mac  $Stage  $Status"
}

function Test-SettingsFile {
    [CmdletBinding()]
    param ([string]$Path)

    $expected = @{
        wic_hsi = '7'
        ap_ch = '6'
        ap_proto = '0'
        ap_port = '3333'
        uart_baud = '921600'
        ap_ip = '192.168.80.1'
        gps_sett = '9600_0_8_0'
        gps_init = '$PMTK220,1000$PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0'
    }
    # Типы и предельная длина в байтах без завершающего нуля из main/wican_settings.{c,h}.
    $numeric = @('wic_hsi', 'ble_pass', 'ap_ch', 'ap_proto', 'ap_port', 'uart_baud')
    $optional = @{ wic_name = 14; sta_ssid = 31; sta_pass = 63; ws_addr = 230; ws_uin = 16 }
    $allowed = @($expected.Keys) + @('wic_pass', 'ble_pass', 'ap_pass') + @($optional.Keys)
    $values = @{}
    $sections = [ordered]@{}
    $section = $null
    $number = 0
    foreach ($line in [IO.File]::ReadLines($Path)) {
        $number++
        if ($line -match '^\s*([;#].*)?$') {
            continue
        }
        if ($line -match '^\s*\[(Setting[0-9]+)\]\s*$') {
            $section = $Matches[1]
            if ($values.Count -gt 0 -or $sections.Contains($section)) {
                throw "INI, строка $number. Смешаны форматы или повтор секции."
            }
            $sections[$section] = @{}
            continue
        }
        if ($null -ne $section) {
            # Только первый знак равенства разделяет поле и значение. Не удаляем #, ; или $ внутри value.
            if ($line -notmatch '^\s*(name|value|decimal)\s*=(.*)$') {
                throw "INI, строка $number. В [$section] допустимы только name, value, decimal."
            }
            $field = $Matches[1]
            if ($sections[$section].ContainsKey($field)) {
                throw "INI, строка $number. Повтор поля $field в [$section]."
            }
            $sections[$section][$field] = $Matches[2].Trim()
            continue
        }
        if ($line -cnotmatch '^\s*(?:"([a-z_]+)"|([a-z_]+))\s*=\s*(?:"([^"]*)"|([^"\s]*))\s*$') {
            throw "INI, строка $number. Ожидается имя=значение или [SettingNN]."
        }
        $key = $Matches[1] ?? $Matches[2]
        if ($key -cnotin $allowed -or $values.ContainsKey($key)) {
            throw "INI, строка $number. Неизвестный или повторный параметр."
        }
        $values[$key] = $Matches[3] ?? $Matches[4]
    }
    foreach ($name in $sections.Keys) {
        $record = $sections[$name]
        foreach ($field in @('name', 'value', 'decimal')) {
            if (-not $record.ContainsKey($field)) {
                throw "INI, [$name]. Отсутствует поле $field."
            }
        }
        $key = $record['name']
        if ($key -cnotin $allowed -or $values.ContainsKey($key)) {
            throw "INI, [$name]. Неизвестный или повторный параметр."
        }
        $decimal = if ($key -in $numeric) { 'true' } else { 'false' }
        if ($record['decimal'] -ne $decimal) {
            throw "INI, [$name]. Для $key ожидается decimal=$decimal."
        }
        $values[$key] = $record['value']
    }
    foreach ($key in $optional.Keys) {
        if ($values.ContainsKey($key) -and $Utf8.GetByteCount($values[$key]) -gt $optional[$key]) {
            throw "INI, превышена допустимая длина $key."
        }
    }
    foreach ($key in $expected.Keys) {
        if ($values[$key] -cne $expected[$key]) {
            throw "INI не соответствует профилю, параметр $key."
        }
    }
    if ($values['wic_pass'] -notmatch '^[ -~]{6,16}$' -or
        $values['ble_pass'] -notmatch '^[0-9]{1,6}$' -or [int]$values['ble_pass'] -lt 1 -or
        $values['ap_pass'] -notmatch '^[0-9]{7,10}$' -or [long]$values['ap_pass'] -le 1000000 -or
        [long]$values['ap_pass'] -gt 4294967295) {
        throw 'Проверьте состав INI и ограничения wic_pass, ble_pass, ap_pass.'
    }
}

function Test-FlashLayout {
    [CmdletBinding()]
    param ()

    # Для RSA ESP-IDF 5.5.5 выставляет keep. Физический объём проверяем отдельно через flash_id.
    $seen = @{}
    $options = @{}
    $tokens = ([IO.File]::ReadAllText((Join-Path $Build 'flash_args')).Trim() -split '\s+')
    if ($tokens.Count % 2 -ne 0) {
        throw 'Некорректный flash_args.'
    }
    for ($i = 0; $i -lt $tokens.Count; $i += 2) {
        $argument = $tokens[$i]
        $value = $tokens[$i + 1]
        if ($argument -cmatch '^--flash[_-](mode|freq|size)$') {
            $options.Add($Matches[1], $value)
            continue
        }
        $relative = $value.Replace('\', '/')
        if ($argument -notmatch '^0x[0-9a-f]{1,8}$' -or -not $Images.Contains($relative) -or
            [Convert]::ToInt64($argument, 16) -ne $Images[$relative]) {
            throw 'Неожиданный файл, адрес или параметр в flash_args.'
        }
        $seen.Add($relative, $true)
        $size = ([IO.FileInfo](Join-Path $Build $relative)).Length
        $limit = switch ($Images[$relative]) {
            0 { 0xC000 }
            0xC000 { 0x1000 }
            0xD000 { 0x2000 }
            0x20000 { 0x1C0000 }
        }
        if ($size -le 0 -or $size -gt $limit) {
            throw "Неверный размер $relative."
        }
    }
    if ($seen.Count -ne 4 -or $options['mode'] -ne 'dio' -or
        $options['freq'] -ne '80m' -or $options['size'] -notin @('keep', '4MB')) {
        throw 'Проверьте четыре образа, режим dio, частоту 80m и размер keep/4MB в flash_args.'
    }
}

function Test-ImageSignature {
    [CmdletBinding()]
    param ([string]$Image, [string]$Key, [int]$Block, [int]$Count)

    $arguments = @('-m', 'espsecure', 'verify_signature', '--version', '2', '--keyfile', $Key, $Image)
    $check = "espsecure verify_signature ($Image, $Key)"
    $response = Invoke-Tool -File $Python -Arguments $arguments -CheckName $check
    $valid = [regex]::Matches($response, 'Signature block \d is valid \(RSA\)\.')
    $verified = [regex]::Matches($response, 'Signature block (\d) verification successful using the supplied key')
    if ($valid.Count -ne $Count -or $verified.Count -ne 1 -or $verified[0].Groups[1].Value -ne "$Block") {
        throw "Неверная подпись $Image, блок $Block."
    }
}

function Get-KitHashes {
    [CmdletBinding()]
    [OutputType([System.Collections.Specialized.OrderedDictionary])]
    param ()

    $files = @('primary.pem', 'backup.pem', 'hmac4.bin', 'hmac5.bin', 'wican_settings.ini',
        'MfcGuardant.exe', 'build_rel/flash_args')
    foreach ($image in $Images.Keys) {
        $files += "build_rel/$image"
    }
    $hashes = [ordered]@{}
    foreach ($file in $files) {
        $path = Join-Path $Kit $file
        # Удерживаем входные файлы открытыми без совместной записи до завершения прохода.
        $handle = [IO.File]::Open($path, 'Open', 'Read', 'Read')
        $Handles.Add($handle)
        $hashes[$file] = (Get-FileHash -InputStream $handle -Algorithm SHA256).Hash
    }
    return $hashes
}

function Test-Kit {
    [CmdletBinding()]
    param ()

    $idf = Join-Path $env:IDF_PATH 'tools/idf.py'
    if ($Program) {
        $tempRoot = [IO.Path]::GetPathRoot([IO.Path]::GetTempPath())
        if (-not $IsWindows -or $tempRoot -notmatch '^[A-Za-z]:' -or
            [IO.DriveInfo]::new($tempRoot).DriveFormat -ne 'NTFS' -or
            [IO.DriveInfo]::new($tempRoot).DriveType -ne 'Fixed') {
            throw 'Для записи требуется Windows с локальным фиксированным томом NTFS для TEMP.'
        }
    }
    $release = Invoke-Tool -File $Python -Arguments @($idf, '--version') -CheckName 'idf.py --version'
    if ($release -cnotmatch '(?m)^ESP-IDF v5\.5\.5\s*$') {
        throw 'idf.py --version не подтвердил ESP-IDF v5.5.5.'
    }
    $version = Invoke-Tool -File $Python -Arguments @('-m', 'esptool', 'version') -CheckName 'esptool version'
    if ($version -notmatch '(?m)^4\.14\.0\s*$') {
        throw 'esptool version не подтвердил esptool 4.14.0.'
    }
    if (-not $ExportCandidate) {
        $approved = Get-Content -LiteralPath $Manifest -Raw | ConvertFrom-Json -AsHashtable
        if ($approved.KeySetId -isnot [string] -or $approved.KeySetId -cne $KeySetId -or
            $approved.SHA256.Count -ne $Hashes.Count) {
            throw 'Не совпадает KeySetId или состав комплекта.'
        }
        foreach ($file in $Hashes.Keys) {
            if ($approved.SHA256[$file] -isnot [string] -or $approved.SHA256[$file] -ne $Hashes[$file]) {
                throw "Не совпадает SHA-256 файла $file."
            }
        }
    }
    foreach ($key in @('primary.pem', 'backup.pem')) {
        $pem = [IO.File]::ReadAllText((Join-Path $Kit $key))
        if ($pem -match 'PRIVATE KEY' -or $pem -notmatch 'BEGIN (RSA )?PUBLIC KEY') {
            throw "Нужен открытый ключ $key."
        }
    }
    foreach ($key in @('hmac4.bin', 'hmac5.bin')) {
        if ((Get-Item -LiteralPath (Join-Path $Kit $key)).Length -ne 32) {
            throw "Ожидается 32 байта в $key."
        }
    }
    if ($Hashes['hmac4.bin'] -eq $Hashes['hmac5.bin']) {
        throw 'HMAC4 и HMAC5 совпадают.'
    }
    Test-SettingsFile -Path $Ini
    Test-FlashLayout
    $loader = 'build_rel/bootloader/bootloader.bin'
    Test-ImageSignature -Image $loader -Key primary.pem -Block 0 -Count 2
    Test-ImageSignature -Image $loader -Key backup.pem -Block 1 -Count 2
    Test-ImageSignature -Image "build_rel/$BuildName" -Key primary.pem -Block 0 -Count 1
}

function Invoke-EspTool {
    [CmdletBinding()]
    [OutputType([string])]
    param (
        [string[]]$Arguments,
        [switch]$Efuse,
        [string]$Directory = $Kit
    )

    $module = if ($Efuse) { 'espefuse' } else { 'esptool' }
    # esptool 4.14 начинает синхронизацию на min(115200, baud), espefuse сразу использует baud.
    # До последней команды сохраняем общую скорость даже без аппаратного сброса.
    $speed = [Math]::Min(115200, $BaudRate)
    if (-not $Efuse -and $Arguments[0] -eq 'write_flash') {
        $speed = $BaudRate
    }
    $prefix = @('-m', $module, '--chip', 'esp32c3', '-b', "$speed", '-p', $Port, '--before', 'no_reset')
    if (-not $Efuse) {
        $prefix += @('--after', 'no_reset')
    }
    Invoke-Tool -File $Python -Arguments ($prefix + $Arguments) -Directory $Directory -Seconds 600
}

function Get-EfuseState {
    [CmdletBinding()]
    [OutputType([hashtable])]
    param (
        [ValidateSet('before', 'after')]
        [string]$Suffix
    )

    # Для промежуточных проверок нужен чистый JSON без служебного вывода espefuse.
    $path = if ($Suffix) {
        Join-Path $RunFolder "$($Mac)_efuse_$Suffix.json"
    }
    else {
        [IO.Path]::GetTempFileName()
    }
    try {
        $null = Invoke-EspTool -Efuse -Arguments @('summary', '--format', 'json', '--file', $path)
        $null = Invoke-EspTool -Efuse -Arguments @('check_error')
        $state = Get-Content -LiteralPath $path -Raw | ConvertFrom-Json -AsHashtable
    }
    finally {
        if (-not $Suffix) {
            [IO.File]::Delete($path)
        }
    }

    if ($state.MAC.readable -ne $true -or $state.MAC.value -notmatch '^([0-9a-f:]{17})(?: \(OK\))?$' -or
        $Matches[1].Replace(':', '') -ne $Mac) {
        throw 'MAC из eFuse не соответствует flash_id.'
    }
    return $state
}

function Test-EfuseState {
    [CmdletBinding()]
    param (
        [hashtable]$State,
        [hashtable]$Before,
        [switch]$ReuseKeys
    )

    $required = @(
        'SECURE_BOOT_EN', 'SPI_BOOT_CRYPT_CNT', 'DIS_DOWNLOAD_MODE', 'ENABLE_SECURITY_DOWNLOAD',
        'SECURE_BOOT_KEY_REVOKE0', 'SECURE_BOOT_KEY_REVOKE1', 'SECURE_BOOT_KEY_REVOKE2', 'SECURE_VERSION'
    )
    $writable = @('DIS_DOWNLOAD_MANUAL_ENCRYPT', 'DIS_DOWNLOAD_ICACHE', 'DIS_PAD_JTAG',
        'DIS_USB_JTAG', 'DIS_DIRECT_BOOT', 'RD_DIS')
    foreach ($field in ($required + $writable)) {
        $entry = $State[$field]
        if ($entry.readable -isnot [bool] -or -not $entry.readable -or
            $entry.writeable -isnot [bool] -or -not $entry.writeable -or
            $entry.raw_value -notmatch '^0x[0-9a-f]+$') {
            throw "Нет доступа к eFuse $field."
        }
        if ($field -in $required -and $entry.raw_value -notmatch '^0x0+$') {
            throw "Ненулевое значение eFuse $field."
        }
        if ($Before -and $field -ne 'RD_DIS' -and $entry.raw_value -ne $Before[$field].raw_value) {
            throw "Изменилась eFuse $field."
        }
    }
    $rd = [Convert]::ToInt32($State.RD_DIS.raw_value, 16)
    # Биты 0..2 должны оставаться свободными, 3..5 допускаются только вместе.
    $keysLocked = $ReuseKeys -or ($null -ne $Before)
    $expected = if ($keysLocked) { 0x38 } else { 0 }
    if (($rd -band 0x3F) -ne $expected -or
        ($Before -and $rd -ne ([Convert]::ToInt32($Before.RD_DIS.raw_value, 16) -bor 0x38))) {
        throw 'Неверное состояние RD_DIS.'
    }
    foreach ($index in 0..5) {
        $block = $State["BLOCK_KEY$index"]
        $purpose = $State["KEY_PURPOSE_$index"]
        $locked = $keysLocked -and $index -ge 3
        $usage = if ($locked) { 'HMAC_UP' } else { 'USER' }
        if ($block.readable -isnot [bool] -or $block.writeable -isnot [bool] -or
            $purpose.writeable -isnot [bool] -or $purpose.readable -isnot [bool] -or
            $block.readable -eq $locked -or $block.writeable -eq $locked -or
            $purpose.writeable -eq $locked -or -not $purpose.readable -or $purpose.value -cne $usage) {
            throw "Назначение или защита BLOCK_KEY$index не соответствует профилю."
        }
        if (-not $locked -and $block.raw_value -notmatch '^0x0{64}$') {
            throw "BLOCK_KEY$index занят."
        }
    }
}

function Write-DeviceKeys {
    [CmdletBinding()]
    param ()

    $path = Join-Path ([IO.Path]::GetTempPath()) "WiCAN_$($Mac)_$RunId.bin"
    $key = [byte[]]::new(32)
    $created = $false
    try {
        # Файл создаётся сразу с закрытым ACL. В аргументах передаются только пути.
        $acl = [Security.AccessControl.FileSecurity]::new()
        $acl.SetAccessRuleProtection($true, $false)
        $owner = [Security.Principal.WindowsIdentity]::GetCurrent().User
        $acl.AddAccessRule([Security.AccessControl.FileSystemAccessRule]::new($owner, 'FullControl', 'Allow'))
        $stream = [IO.FileSystemAclExtensions]::Create(
            [IO.FileInfo]$path, 'CreateNew', 'FullControl', 'None', 4096, 'WriteThrough', $acl
        )
        $created = $true
        try {
            [Security.Cryptography.RandomNumberGenerator]::Fill($key)
            $stream.Write($key, 0, $key.Length)
            $stream.Flush($true)
        } finally {
            $stream.Dispose()
        }
        $arguments = @('--do-not-confirm', 'burn_key',
            'BLOCK_KEY3', $path, 'HMAC_UP',
            'BLOCK_KEY4', 'hmac4.bin', 'HMAC_UP',
            'BLOCK_KEY5', 'hmac5.bin', 'HMAC_UP')
        $null = Invoke-EspTool -Efuse -Arguments $arguments
    } finally {
        [Array]::Clear($key, 0, $key.Length)
        if ($created) {
            [IO.File]::Delete($path)
        }
    }
}

function Invoke-Provisioning {
    [CmdletBinding()]
    param ()

    $script:Stage = 'Identify'
    $script:Failure = 'QUARANTINE'
    $info = Invoke-EspTool -Arguments @('flash_id')
    if ($info -notmatch '(?m)^MAC: ((?:[0-9a-f]{2}:){5}[0-9a-f]{2})\s*$') {
        throw 'Нет MAC в ответе flash_id.'
    }
    $script:Mac = $Matches[1].Replace(':', '').ToUpperInvariant()
    $script:RunFolder = Join-Path $Logs "$($Mac)_$RunId"
    $null = [IO.Directory]::CreateDirectory($RunFolder)
    [IO.File]::WriteAllText((Join-Path $RunFolder "$($Mac)_flash_id.txt"), $info)
    if ($Mac -eq '000000000000' -or ([Convert]::ToInt32($Mac.Substring(0, 2), 16) -band 1)) {
        throw 'Недопустимый MAC.'
    }
    if ($info -notmatch '(?m)^Chip is ESP32-C3\b[^\r\n]*\(revision v(\d+\.\d+)\)\s*$') {
        throw 'Нужен ESP32-C3 с известной ревизией.'
    }
    $Provision.ChipRevision = $Matches[1]
    if ([version]$Provision.ChipRevision -lt [version]'0.3' -or
        [version]$Provision.ChipRevision -gt [version]'1.99' -or
        $info -notmatch '(?m)^Detected flash size: 4MB\s*$') {
        throw 'Ревизия или объём Flash вне допуска.'
    }
    foreach ($name in $Headers.Keys) {
        $csv = Join-Path $Journal "$name.csv"
        if (Select-String -LiteralPath $csv -Pattern ('^(?:[^,]*,){2}"?' + $Mac + '"?,') -Quiet) {
            throw 'MAC уже зарегистрирован. Повторная подготовка запрещена.'
        }
    }
    $script:Stage = 'Before'
    $before = Get-EfuseState -Suffix before
    # Зафиксировать профиль до подтверждения. Все три блока проверяются при каждом чтении.
    $reuseKeys = $before.KEY_PURPOSE_3.value -ceq 'HMAC_UP'
    Test-EfuseState -State $before -ReuseKeys:$reuseKeys
    if ($before.Contains('OPTIONAL_UNIQUE_ID')) {
        $Provision.OptionalUniqueID = $before.OPTIONAL_UNIQUE_ID.raw_value
    }
    if ($reuseKeys) {
        Write-Warning "$Mac BLOCK_KEY3, BLOCK_KEY4 и BLOCK_KEY5 уже защищены (HMAC_UP). Запись пропущена. Значения ключей не проверены."
        $answer = Read-Host "ESP32-C3 $Mac. Для стирания flash с сохранением существующих ключей введите OK"
    } else {
        $answer = Read-Host "ESP32-C3 $Mac. Для стирания flash и необратимой записи eFuse введите OK"
    }
    if ($answer -cne 'OK') {
        throw 'Оператор не подтвердил операцию.'
    }
    Set-StationStatus -Status STARTED

    # Не стирать другой адаптер, если кабель переключили во время подтверждения.
    $confirmed = Get-EfuseState
    Test-EfuseState -State $confirmed -ReuseKeys:$reuseKeys
    $script:Stage = 'Erase'
    $script:Failure = 'FAIL'
    $null = Invoke-EspTool -Arguments @('erase_flash')
    $script:Failure = 'QUARANTINE'
    if (-not $reuseKeys) {
        Set-StationStatus -Status EFUSE_PENDING
        $script:Stage = 'BurnKey'
        $current = Get-EfuseState
        Test-EfuseState -State $current
        foreach ($index in 3..5) {
            $Provision["HMAC$index"] = 'UNKNOWN'
        }
        Write-DeviceKeys
    }

    $script:Stage = 'After'
    $after = Get-EfuseState -Suffix after
    Test-EfuseState -State $after -Before $before
    foreach ($index in 3..5) {
        $Provision["HMAC$index"] = if ($reuseKeys) { 'REUSED' } else { 'OK' }
    }
    if ($reuseKeys) {
        Set-StationStatus -Status EFUSE_REUSED
    } else {
        Set-StationStatus -Status EFUSE_OK
    }

    $script:Stage = 'WriteFlash'
    $Provision.FlashWrite = 'FAIL'
    $null = Invoke-EspTool -Arguments @('write_flash', '@flash_args') -Directory $Build
    $Provision.FlashWrite = 'OK'
    $Provision.Status = 'PROVISIONED'
    Set-StationStatus -Status PROVISIONED
    Write-Record -Name provision_log -Values $Provision
}

function Invoke-Admin {
    [CmdletBinding()]
    [OutputType([string])]
    param ([string[]]$Arguments, [string]$Label, [int]$Seconds = 120)

    $reply = Invoke-Tool -File $Admin -Arguments $Arguments -Seconds $Seconds -RequireOk
    $lines = @($reply -split '[\r\n]+' | Where-Object { $_.Trim().Length -gt 0 })
    if ($Label) {
        # Исключаем возможный вывод значений INI. Сохраняем проверенный ответ и диагностику.
        $safe = foreach ($line in $lines) {
            if ($line.Trim() -ceq 'OK' -or ($Label -eq 'boot' -and $line -cmatch 'WiC_\(') -or
                ($Label -eq 'debug' -and $line -cmatch '^(Crash:|Dbg:)')) {
                $line
            }
        }
        [IO.File]::WriteAllLines((Join-Path $RunFolder "$($Mac)_wican_$Label.txt"), [string[]]$safe, $Utf8)
    }
    return $reply
}

function Test-DeviceInfo {
    [CmdletBinding()]
    param ([string]$Reply)

    $lines = @($Reply -split '[\r\n]+' | Where-Object { $_ -cmatch 'WiC_\(' })
    $versions = 'fv:{0},hv:{1}' -f $Provision.FW.Insert(1, '.'), $Provision.HW.Insert(1, '.')
    $pattern = 'WiC_\(' + [regex]::Escape($versions) +
        '\{sec\.1\},mf:\d+,mm:\d+,a:([0-9a-fA-F]{12})(?:,w:[^)]*)?\)'
    if ($lines.Count -ne 1 -or $lines[0] -cnotmatch $pattern -or $Matches[1] -ne $Mac) {
        throw 'Не совпадает MAC, FW, HW или строка защиты WiC_.'
    }
    foreach ($field in $Security) {
        $Verification[$field] = 'OK'
    }
    $Verification.SecureVersion = 1
}

function Invoke-Verification {
    [CmdletBinding()]
    param ()

    $script:Phase = 'verification'
    $script:Stage = 'FirstBoot'
    $script:Failure = 'QUARANTINE'
    Set-StationStatus -Status BOOT_PENDING
    Write-Host 'Переподключите USB без BOOT. После включения не отключайте питание и не нажимайте RESET.'
    $null = Read-Host 'Сразу после подключения нажмите Enter'
    Start-Sleep -Seconds 5
    # Один вызов MFC удерживает COM и повторяет PING. Внешний таймаут учитывает запуск процесса.
    $null = Invoke-Admin -Arguments @('-ping_stc', '90') -Seconds 95
    Set-StationStatus -Status BOOT_OK

    $script:Stage = 'Security'
    $info = Invoke-Admin -Arguments @('-read_info') -Label boot
    Test-DeviceInfo -Reply $info
    Set-StationStatus -Status SECURITY_OK

    $script:Stage = 'InitSettings'
    $script:Failure = 'FAIL'
    $Verification.Settings = 'FAIL'
    $null = Invoke-Admin -Arguments @('-init_settings', $Ini)
    Set-StationStatus -Status CONFIGURED
    $script:Stage = 'Restart'
    Start-Sleep -Seconds 3
    $null = Invoke-Admin -Arguments @('-ping_stc', '15') -Seconds 20

    $script:Stage = 'VerifySettings'
    $null = Invoke-Admin -Arguments @('-verify_settings', $Ini) -Label configured
    $Verification.Settings = 'OK'
    $script:Stage = 'ReadDebug'
    $debug = Invoke-Admin -Arguments @('-read_debug') -Label debug
    $crash = @($debug -split '[\r\n]+' | Where-Object { $_ -cmatch '^Crash:' })
    if ($crash.Count -ne 1 -or $crash[0] -cnotmatch '^Crash:total=(\d+)\|') {
        throw 'Отсутствует однозначная диагностика Crash.'
    }
    $Verification.CrashCount = [int]$Matches[1]
    if ($crash[0].Trim() -cne 'Crash:total=0|last=UNKNOWN|restart=SW_RESET') {
        throw 'Обнаружена авария или неверная причина перезапуска.'
    }
    Set-StationStatus -Status SETTINGS_OK

    Write-Host "Стендовые проверки $Mac. Подтверждайте только фактически выполненные тесты."
    foreach ($test in $Tests.Keys) {
        $script:Stage = $test
        $Verification[$test] = 'FAIL'
        if ((Read-Host "$($Tests[$test]) — введите OK при успехе") -cne 'OK') {
            throw "Стенд не подтвердил $test."
        }
        $Verification[$test] = 'OK'
        Set-StationStatus -Status TEST_OK
    }
    $script:Stage = 'Complete'
    $Verification.Result = 'PASS'
    Write-Record -Name verification_log -Values $Verification
    Set-StationStatus -Status PASS
}

$Provision = [ordered]@{
    ChipRevision = ''
    OptionalUniqueID = ''
    FW = ''
    HW = ''
    KeySetID = $KeySetId
    HMAC3 = 'SKIP'
    HMAC4 = 'SKIP'
    HMAC5 = 'SKIP'
    FlashWrite = 'SKIP'
    Status = ''
}
$Verification = [ordered]@{}
foreach ($field in ($Headers.verification_log.Split(',') | Select-Object -Skip 3)) {
    $Verification[$field] = 'SKIP'
}

$Handles = [Collections.Generic.List[IO.FileStream]]::new()
$lock = $null
$journalReady = $false
$exitCode = 0
try {
    $projectBuild = Get-ProjectBuild
    $BuildName = $projectBuild.FileName
    $Images[$BuildName] = 0x20000
    $Provision.FW = $projectBuild.FW
    $Provision.HW = $projectBuild.HW
    $Kit = (Get-Item -LiteralPath $Kit).FullName
    $Build = Join-Path $Kit 'build_rel'
    $Admin = Join-Path $Kit 'MfcGuardant.exe'
    $Ini = Join-Path $Kit 'wican_settings.ini'
    $Python = (Get-Command -Name $Python -CommandType Application | Select-Object -First 1).Source
    $Hashes = Get-KitHashes
    Test-Kit
    if ($ExportCandidate) {
        [ordered]@{ KeySetId = $KeySetId; SHA256 = $Hashes } | ConvertTo-Json -Depth 3
        return
    }

    $Journal = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Journal)
    $Logs = Join-Path $Journal 'logs'
    $null = [IO.Directory]::CreateDirectory($Logs)
    $lock = [IO.File]::Open((Join-Path $Journal 'station.lock'), 'OpenOrCreate', 'ReadWrite', 'None')
    Initialize-Journal
    $journalReady = $true
    Write-Host "Комплект $KeySetId проверен. Журналы доступны."
    if ($Program) {
        $null = Read-Host "Подключите один адаптер к $Port и вручную переведите его в BOOT. Нажмите Enter"
        Invoke-Provisioning
        Invoke-Verification
    }
} catch {
    $exitCode = if ($Failure -eq 'QUARANTINE') { 2 } else { 1 }
    $reason = $_.Exception.Message -replace '[\r\n]+', ' '
    if ($Stage -eq 'FirstBoot') {
        [Console]::Error.WriteLine('Не отключайте питание и не сбрасывайте ESP32 до решения оператора.')
    }
    [Console]::Error.WriteLine("$Stage $Failure — $reason")
    if ($journalReady -and $Stage -ne 'Preflight') {
        if ($Phase -eq 'provision') {
            $Provision.Status = $Failure
            $result = $Provision
        } else {
            $Verification.Result = $Failure
            $result = $Verification
        }
        $details = [ordered]@{
            Stage = $Stage
            Status = $Failure
            ErrorCode = $Code
            ErrorDescription = $reason
        }
        foreach ($target in @('transitions', 'error', 'log')) {
            try {
                switch ($target) {
                    'transitions' { Set-StationStatus -Status $Failure }
                    'error' { Write-Record -Name "$($Phase)_error" -Values $details }
                    'log' { Write-Record -Name "$($Phase)_log" -Values $result }
                }
            } catch {
                [Console]::Error.WriteLine("Не удалось записать $target. Проверьте журнал вручную.")
            }
        }
    }
} finally {
    foreach ($handle in $Handles) {
        $handle.Dispose()
    }
    if ($null -ne $lock) {
        $lock.Dispose()
    }
}
exit $exitCode
