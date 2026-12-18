# Windows PowerShell 5.1. Read only the authenticated robot card's Linux partition.
[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
$guard=Join-Path $PSScriptRoot 'card.ps1'
if((Get-FileHash -LiteralPath $guard).Hash -ne 'fd2a13c0b0eb2601065050b5201fdf93fb1516bb913430a404e902b4f5093c2a'){throw 'Card identity checker mismatch'}
$stamp=Get-Date -Format yyyyMMdd-HHmmss
$dest=Join-Path $PSScriptRoot ("before-clock-"+$stamp+".ext4")
$reader=$null
$output=$null
try {
    & $guard -Action Verify
    Add-Type -TypeDefinition @'
using System;
using System.IO;
using System.ComponentModel;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
public static class AkaOriginalReader {
    [DllImport("kernel32.dll", CharSet=CharSet.Unicode, ExactSpelling=true, SetLastError=true)]
    private static extern SafeFileHandle CreateFileW(string path, uint access, uint share,
        IntPtr security, uint creation, uint flags, IntPtr template);
    public static FileStream OpenOriginal() {
        SafeFileHandle h = CreateFileW(@"\\.\PhysicalDrive1", 0x80000000u, 3u,
            IntPtr.Zero, 3u, 0u, IntPtr.Zero);
        if (h.IsInvalid) throw new Win32Exception(Marshal.GetLastWin32Error());
        try { return new FileStream(h, FileAccess.Read, 1048576, false); }
        catch { h.Dispose(); throw; }
    }
}
'@
    $reader=[AkaOriginalReader]::OpenOriginal()
    if(!$reader.CanRead -or $reader.CanWrite){throw 'Reader must be read only'}
    $bytes=New-Object byte[] (1MB)
    if($reader.Read($bytes,0,1MB) -ne 1MB){throw 'Short read'}
    $hash=[Security.Cryptography.SHA256]::Create()
    if([BitConverter]::ToString($hash.ComputeHash($bytes)).Replace('-','') -ne '9423067702dff409d9c8a3ed0d9a167668e1ffd9097abdd3c29f289425e5c5d0'){throw 'Unexpected header'}
    $reader.Position=95125504
    if($reader.Read($bytes,0,8192) -ne 8192 -or [BitConverter]::ToString($hash.ComputeHash($bytes,0,8192)).Replace('-','') -ne 'c587e22a5bc735f31c8b758871efe2808a0964bedf05680e4983d881695e39b8'){throw 'Card pairing mismatch'}
    $reader.Position=61MB
    $output=[IO.File]::Open($dest,[IO.FileMode]::CreateNew,[IO.FileAccess]::Write,[IO.FileShare]::None)
    for($i=0;$i -lt 100;$i++){
        if($reader.Read($bytes,0,1MB) -ne 1MB){throw 'Incomplete card read'}
        $output.Write($bytes,0,1MB)
    }
    $output.Flush($true)
    $output.Dispose()
    $reader.Dispose()
    [IO.File]::WriteAllText($dest+'.sha256',(Get-FileHash -LiteralPath $dest).Hash)
} catch {
    [IO.File]::WriteAllText($dest+'.error',$_.Exception.Message)
    exit 1
} finally {
    if($reader){$reader.Dispose()}
    if($output){$output.Dispose()}
}
