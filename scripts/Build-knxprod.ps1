<#
.SYNOPSIS
  Erzeugt unter Windows die Datei src\WN90LP.knxprod fuer den ETS-Import (und include\knxprod.h).
.DESCRIPTION
  Voraussetzungen: installierte ETS, OpenKNXproducer (im PATH oder unter ~\bin), Git und Python 3
  (nur fuer die OpenKNX-Bibliotheken in lib\). Aufruf aus einem beliebigen Ordner:

    powershell -ExecutionPolicy Bypass -File scripts\Build-knxprod.ps1

  Der Ordner release\ wird nicht angetastet.
.PARAMETER Restore
  Bibliotheken in lib\ auf den Stand aus dependencies.txt bringen, auch wenn sie bereits vorhanden sind.
#>
param([switch]$Restore)

# Nur ASCII in dieser Datei: Windows PowerShell 5.1 liest Skripte ohne BOM nicht als UTF-8
$ErrorActionPreference = "Stop"
$minVersion = [version]"4.3.12"
$root = Split-Path -Parent $PSScriptRoot

function Fail($text)
{
    Write-Host "FEHLER: $text" -ForegroundColor Red
    exit 1
}

# OpenKNXproducer suchen und Version pruefen
$producer = $null
$cmd = Get-Command "OpenKNXproducer.exe" -ErrorAction SilentlyContinue
if ($cmd) { $producer = $cmd.Source }
else
{
    $candidate = Join-Path $HOME "bin\OpenKNXproducer.exe"
    if (Test-Path -PathType Leaf $candidate) { $producer = $candidate }
}
if (!$producer)
{
    Fail "OpenKNXproducer.exe nicht gefunden (PATH oder $HOME\bin). Download: https://github.com/OpenKNX/OpenKNXproducer/releases"
}
$versionText = (& $producer version | Out-String)
if ($versionText -notmatch "(\d+\.\d+\.\d+)") { Fail "Version von OpenKNXproducer nicht erkannt: $versionText" }
if ([version]$Matches[1] -lt $minVersion) { Fail "OpenKNXproducer $($Matches[1]) ist zu alt, benoetigt wird mindestens $minVersion" }
Write-Host "OpenKNXproducer $($Matches[1]): $producer"

Push-Location $root
try
{
    # OpenKNX-Bibliotheken: fehlende immer holen, vorhandene nur mit -Restore aktualisieren
    $libs = Get-Content "dependencies.txt" | Where-Object { $_ -match "\slib/\S+\s" } | ForEach-Object { ($_ -split "\s+")[2] }
    $missing = @($libs | Where-Object { !(Test-Path -PathType Container $_) })
    if ($Restore -or $missing.Count -gt 0)
    {
        $python = $null
        foreach ($name in "py", "python")
        {
            if (Get-Command $name -ErrorAction SilentlyContinue) { $python = $name; break }
        }
        if (!$python) { Fail "Python 3 nicht gefunden, wird fuer restore\restore.py benoetigt" }
        & $python "restore/restore.py"
        if ($LASTEXITCODE -ne 0) { Fail "restore.py fehlgeschlagen (Code $LASTEXITCODE)" }
    }

    # Der Ausgabepfad muss absolut sein
    $knxprod = Join-Path $root "src\WN90LP.knxprod"
    $start = Get-Date
    & $producer create --Debug -h include/knxprod.h -o $knxprod src/WN90LP
    if ($LASTEXITCODE -ne 0) { Fail "OpenKNXproducer fehlgeschlagen (Code $LASTEXITCODE)" }

    # Ohne ETS entstehen nur Header und Debug-XML: eine alte Datei nicht als Ergebnis melden
    if (!(Test-Path -PathType Leaf $knxprod) -or (Get-Item $knxprod).LastWriteTime -lt $start.AddSeconds(-2))
    {
        Fail "Es wurde keine neue .knxprod erzeugt. Ist die ETS auf diesem Rechner installiert?"
    }
    $app = ([xml](Get-Content -Raw -Encoding UTF8 "src\WN90LP.conf.xml")).KNX.config |
        Where-Object { $_.name -eq "%WX_ApplicationVersion%" } | Select-Object -ExpandProperty value
    Write-Host ""
    Write-Host "Fertig: Applikation $app" -ForegroundColor Green
    Write-Host $knxprod
}
finally
{
    Pop-Location
}
