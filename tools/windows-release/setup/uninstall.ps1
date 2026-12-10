# --------------------------------------------------------------------
# HeadTracking - Kinect Windows driver uninstall (v1 + v2)
# --------------------------------------------------------------------
#
# Run as administrator (uninstall-kinect.cmd elevates for you). Undoes
# what setup.ps1 did:
#
#   1. Removes every Kinect device instance (present and ghost), so the
#      sensor re-enumerates from scratch on the next bus scan.
#   2. Deletes OUR driver packages (kinect_v1_*.inf / kinect_v2_*.inf,
#      the WinUSB INFs bundled in drivers\) from the Driver Store.
#      Any other Kinect driver (Microsoft Kinect SDK / runtime) is left
#      alone.
#   3. Removes the libwdi signer certificate(s) that setup.ps1 trusted
#      in LocalMachine\Root and LocalMachine\TrustedPublisher. They are
#      identified by the thumbprints of the .cat files in drivers\, so
#      nothing else in those stores is touched.
#   4. Rescans the USB buses. If the Microsoft Kinect runtime driver is
#      still in the Driver Store, Windows binds it right away; if
#      setup.ps1 deleted it, the script says which runtime to reinstall.
#
# Set $env:HEADTRACKING_SETUP_FORCE=1 to skip the confirmation prompt.
# --------------------------------------------------------------------

$ErrorActionPreference = 'Continue'

$principal = New-Object Security.Principal.WindowsPrincipal([Security.Principal.WindowsIdentity]::GetCurrent())
if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
    Write-Host "This script must run as administrator. Use uninstall-kinect.cmd." -ForegroundColor Red
    Read-Host "Press Enter to close"
    exit 1
}

Write-Host "================================================================" -ForegroundColor Cyan
Write-Host " HeadTracking - Kinect driver uninstall" -ForegroundColor Cyan
Write-Host "================================================================" -ForegroundColor Cyan

if (-not $env:HEADTRACKING_SETUP_FORCE) {
    Write-Host ""
    Write-Host " This script will:" -ForegroundColor Yellow
    Write-Host "   * Remove the WinUSB Kinect drivers installed by setup-kinect.cmd." -ForegroundColor Yellow
    Write-Host "   * Remove the certificate that was trusted to install them." -ForegroundColor Yellow
    Write-Host ""
    Write-Host " The HeadTracking plugin and demo will no longer see the Kinect." -ForegroundColor Yellow
    Write-Host " BAM and other Kinect SDK software will work again once the" -ForegroundColor Yellow
    Write-Host " Microsoft Kinect runtime driver is installed (see the end)." -ForegroundColor Yellow
    Write-Host ""
    $answer = Read-Host " Type 'yes' to proceed"
    if ($answer -ne 'yes') {
        Write-Host ""
        Write-Host "Aborted. No changes were made." -ForegroundColor Cyan
        Read-Host "Press Enter to close"
        exit 0
    }
}

$scriptDir = $PSScriptRoot
if (-not $scriptDir) { $scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path }
$driversDir = Join-Path $scriptDir 'drivers'

# Same PID list as setup.ps1 (v1: camera/audio/motor, v2: sensor + hub).
$kinectPids = @('02AD', '02AE', '02B0', '02BB', '02BE', '02BF', '02C2', '02C4', '02D8', '02D9')
$v2Pids = @('02C4', '02D8', '02D9')

# --------------------------------------------------------------------
# 1. Device instances (present + ghosts, union of both queries: see the
#    note in setup.ps1 about Get-PnpDevice on Windows 11).
# --------------------------------------------------------------------
Write-Host ""
Write-Host "[1/4] Removing Kinect device instances..." -ForegroundColor Yellow

$seen = @{}
$devices = @()
$hadV1 = $false
$hadV2 = $false
foreach ($d in @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue) + @(Get-PnpDevice -PresentOnly:$false -ErrorAction SilentlyContinue)) {
    if ($d.InstanceId -match 'USB\\VID_045E&PID_([0-9A-Fa-f]{4})') {
        $devPid = $matches[1].ToUpper()
        if (($kinectPids -contains $devPid) -and -not $seen.ContainsKey($d.InstanceId)) {
            $seen[$d.InstanceId] = $true
            $devices += $d
            if ($v2Pids -contains $devPid) { $hadV2 = $true } else { $hadV1 = $true }
        }
    }
}
$haveForceFlag = ([System.Environment]::OSVersion.Version.Build -ge 22621)
if ($devices.Count -eq 0) {
    Write-Host "  No Kinect device registered." -ForegroundColor Gray
} else {
    foreach ($d in $devices) {
        Write-Host "  Removing device: $($d.FriendlyName) - $($d.InstanceId)"
        $pnpArgs = @('/remove-device', $d.InstanceId, '/subtree')
        if ($haveForceFlag) { $pnpArgs += '/force' }
        & pnputil.exe @pnpArgs | Out-Null
    }
    Write-Host "  $($devices.Count) device instance(s) removed." -ForegroundColor Green
}

# --------------------------------------------------------------------
# 2. Our driver packages only.
# --------------------------------------------------------------------
Write-Host ""
Write-Host "[2/4] Deleting the HeadTracking WinUSB driver packages..." -ForegroundColor Yellow

$installedDrivers = @()
try {
    $installedDrivers = @(Get-WindowsDriver -Online -ErrorAction Stop)
} catch {
    Write-Host "  [FAIL] Get-WindowsDriver failed: $($_.Exception.Message)" -ForegroundColor Red
}

$ourPattern = '(?i)^kinect_v[12]_.*\.inf$'
$otherKinect = @()
$deleted = 0
foreach ($drv in $installedDrivers) {
    $origName = if ($drv.OriginalFileName) { [System.IO.Path]::GetFileName($drv.OriginalFileName) } else { '' }
    if ($origName -match $ourPattern) {
        Write-Host "    - $($drv.Driver)  (orig: $origName)"
        & pnputil.exe /delete-driver $drv.Driver /uninstall 2>&1 | Out-Null
        if ($LASTEXITCODE -ne 0) {
            & pnputil.exe /delete-driver $drv.Driver /force 2>&1 | Out-Null
        }
        if ($LASTEXITCODE -eq 0) {
            $deleted++
        } else {
            Write-Host "      [FAIL] pnputil exit $LASTEXITCODE" -ForegroundColor Red
        }
    } elseif (($origName -match '(?i)kinect|xbox\s*nui') -or ($drv.ProviderName -match '(?i)kinect') -or ($drv.ClassDescription -match '(?i)kinect')) {
        $otherKinect += $drv
    }
}
if ($deleted -eq 0) {
    Write-Host "  None found (already removed?)." -ForegroundColor Gray
} else {
    Write-Host "  $deleted package(s) deleted." -ForegroundColor Green
}

# --------------------------------------------------------------------
# 3. The signer certificate(s) setup.ps1 trusted.
# --------------------------------------------------------------------
Write-Host ""
Write-Host "[3/4] Removing the driver signer certificate..." -ForegroundColor Yellow

$thumbs = @{}
if (Test-Path -Path $driversDir -PathType Container) {
    foreach ($cat in @(Get-ChildItem -Path $driversDir -Filter '*.cat' -Recurse -ErrorAction SilentlyContinue)) {
        $sig = Get-AuthenticodeSignature $cat.FullName
        if ($sig.SignerCertificate) { $thumbs[$sig.SignerCertificate.Thumbprint] = $true }
    }
}
if ($thumbs.Count -eq 0) {
    Write-Host "  No drivers\ folder next to this script: certificate left in place." -ForegroundColor Gray
} else {
    foreach ($storeName in @('Root', 'TrustedPublisher')) {
        $store = New-Object System.Security.Cryptography.X509Certificates.X509Store($storeName, 'LocalMachine')
        $store.Open('ReadWrite')
        try {
            $removed = 0
            foreach ($t in $thumbs.Keys) {
                foreach ($c in @($store.Certificates.Find('FindByThumbprint', $t, $false))) {
                    $store.Remove($c)
                    $removed++
                }
            }
            Write-Host "  [$storeName] $removed certificate(s) removed." -ForegroundColor Green
        } finally {
            $store.Close()
        }
    }
}

# --------------------------------------------------------------------
# 4. Rescan, then report what drives the Kinect now.
# --------------------------------------------------------------------
Write-Host ""
Write-Host "[4/4] Rescanning USB devices..." -ForegroundColor Yellow
& pnputil.exe /scan-devices | Out-Null
Start-Sleep -Seconds 3

foreach ($d in @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | Where-Object {
    $_.InstanceId -match 'USB\\VID_045E&PID_([0-9A-Fa-f]{4})' -and $kinectPids -contains $matches[1].ToUpper()
})) {
    $svc = (Get-PnpDeviceProperty -InstanceId $d.InstanceId -KeyName 'DEVPKEY_Device_Service' -ErrorAction SilentlyContinue).Data
    Write-Host ("  {0,-40} status={1,-8} driver={2}" -f $d.FriendlyName, $d.Status, $svc)
}

Write-Host ""
Write-Host "================================================================" -ForegroundColor Cyan
Write-Host " Done. The HeadTracking drivers are removed." -ForegroundColor Cyan
Write-Host "================================================================" -ForegroundColor Cyan
if ($otherKinect.Count -gt 0) {
    Write-Host " A Microsoft Kinect driver is still installed; Windows uses it again."
    Write-Host " If BAM does not see the sensor, unplug and replug the Kinect."
} else {
    Write-Host " No Microsoft Kinect driver is left in the Driver Store (setup-kinect.cmd"
    Write-Host " removed it). To use BAM or the Kinect SDK again, reinstall the runtime,"
    Write-Host " then unplug and replug the Kinect:"
    if ($hadV2 -or -not $hadV1) {
        Write-Host "   Kinect v2: Kinect for Windows Runtime 2.0"
        Write-Host "              https://www.microsoft.com/en-us/download/details.aspx?id=44559"
    }
    if ($hadV1 -or -not $hadV2) {
        Write-Host "   Kinect v1: Kinect for Windows Runtime 1.8"
        Write-Host "              https://www.microsoft.com/en-us/download/details.aspx?id=40277"
    }
}
Write-Host ""
Read-Host "Press Enter to close"
