"""Create a private, fixed-card Windows deployment script from the verified standby guard."""

import hashlib
import json
import os
from pathlib import Path
import re
import sys

BASE = Path(__file__).resolve().parents[2] / ".local/fastboot"
ORIGINAL = "00071f53b43225fce26badc1946a8883bd358cacc9097de50d4ec54a236c6d89"
GUARD = "4de10a060b7db5d5b8fceadd254c4fd8c6a778e9155e1415a31a9f0b2e831a36"

# All paths and both full-partition hashes pinned. Data before inode. Changes
# are calculated again from the exact input immediately before each write.
PROGRAM = r"""
    const string Before="@BEFORE@";
    const string After="@AFTER@";
    static byte[] Load(string path, string sha) {
        var buf=File.ReadAllBytes(path);
        if (buf.Length!=100*M) throw new InvalidDataException("Bad file length.");
        using(var s=new MemoryStream(buf,false)) Match(s,0,100,sha);
        return buf;
    }
    static int Patch(Stream s,int offset,byte[] old,byte[] target,bool revert){
        int size=4096, changes=0;
        // Boot partition and all neighboring sectors stay outside this range.
        // This exact image has a single block group with 4 metadata changes.
        int[] order={14,1,0,55};
        for(int n=0;n<old.Length;n+=size){
            int j=0;
            while(j<size && old[n+j]==target[n+j]) j++;
            if(j==size) continue;
            changes++;
            if(n/size<1646 && Array.IndexOf(order,n/size)<0)
                throw new InvalidDataException("Unexpected metadata.");
        }
        if(changes!=@BLOCKS@) throw new InvalidDataException("Unexpected count.");
        Match(s,offset,100,revert?After:Before);
        long origin=(long)offset*M;
        for(int n=1646*size;n<old.Length;n+=size){
            int j=0;
            while(j<size && old[n+j]==target[n+j]) j++;
            if(j==size) continue;
            s.Position=origin+n;
            s.Write(target,n,size);
        }
        s.Flush();
        foreach(int block in order){
            int n=block*size;
            s.Position=origin+n;
            s.Write(target,n,size);
        }
        s.Flush();
        return changes;
    }
    public static void Test(string before,string after) {
        byte[] a=Load(before,Before),b=Load(after,After);
        using(var s=new MemoryStream((byte[])a.Clone())) {
            Patch(s,0,a,b,false); Match(s,0,100,After);
            Patch(s,0,b,a,true); Match(s,0,100,Before);
        }
    }
    public static void Update(string before,string after,TextWriter log,bool revert) {
        byte[] a=Load(before,Before),b=Load(after,After);
        string prior=revert?After:Before,next=revert?Before:After;
        using(var vol=Open(@"\\.\D:",0xc0000000u,0)) {
            var num=new byte[12]; IO(vol,0x002d1080,num);
            if(BitConverter.ToUInt32(num,4)!=1 || BitConverter.ToUInt32(num,8)!=1)
                throw new IOException("Wrong volume.");
            IO(vol,0x00090018,null);
            string fat,tail;
            using(var disk=Card(true)) {
                SameCard(disk);
                fat=Hash(disk,1,60); tail=Hash(disk,161,3);
                Match(disk,61,100,prior);
                log.WriteLine("CARD_AND_BACKUP_MATCH");
                IO(vol,0x00090020,null);
                log.WriteLine(revert?"RESTORING_PROGRAM":"INSTALLING_TEN");
                int n=Patch(disk,61,revert?b:a,revert?a:b,revert);
                disk.Flush(true);
                log.WriteLine("CHANGED_4K_BLOCKS="+n);
            }
            using(var check=Card(false)) {
                SameCard(check);
                Match(check,61,100,next);
                Match(check,1,60,fat); Match(check,161,3,tail);
                log.WriteLine("MODE=manual");
                log.WriteLine("FULL_ROOT_SHA256="+next);
                log.WriteLine("BOOT_AND_TAIL_UNCHANGED");
            }
        }
    }
}
'@
Add-Type -TypeDefinition $source
[AkaR09]::Test($backup,$ten)
Write-Output 'OFFLINE_SWAP_AND_RESTORE_OK'
if($Action -eq 'Test'){return}
$log=[IO.StreamWriter]::new([IO.File]::Open((Join-Path $dir ('ten-'+(Get-Date -Format yyyyMMdd-HHmmss)+'.log')),'CreateNew','Write','Read'))
$log.AutoFlush=$true
try {
    & $guard -Action Verify
    [AkaR09]::Update($backup,$ten,$log,($Action -eq 'Restore'))
    $log.WriteLine('COMPLETE')
} catch {
    $log.WriteLine($_.Exception.GetBaseException().Message)
    throw
} finally {$log.Dispose()}
"""


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def make(job):
    info = json.loads((job / "offline.json").read_text())
    guard = BASE / "Standby.ps1"
    if not (
        digest(guard) == GUARD
        and info["mode"] == "manual"
        and info["boot"]["controller"].endswith("balls=10")
        and digest(BASE / "standby.ext4") == info["original_root"] == ORIGINAL
        and digest(job / "root.ext4") == info["new_root"]
        and info["meta_blocks"] == [0, 1, 14, 55]
        and digest(job / "out/prelim") == info["sha256"]
        and 1 < info["changed_blocks"] < 600
    ):
        raise ValueError("Deployment prerequisites do not match")
    old = guard.read_text()
    header = old[old.index("[CmdletBinding()]") : old.index("    const string Before=")]
    header = header.replace(
        "[switch]$Apply", "[ValidateSet('Test','Install','Restore')][string]$Action='Test'"
    )
    header = re.sub(
        r"(?m)^\$backup=.*$",
        """$backup=Join-Path $dir 'ten-before.ext4'
$ten=Join-Path $dir 'ten-after.ext4'""",
        header,
    )
    header = header.replace("649ba1bfb579cf927388787e3a47a813dddccf3448129d03dae74e14e74fbff2", ORIGINAL)
    body = (
        PROGRAM.replace("@BEFORE@", ORIGINAL)
        .replace("@AFTER@", info["new_root"])
        .replace("@BLOCKS@", str(info["changed_blocks"]))
    )
    dest = job / "InstallTen.ps1"
    dest.write_text(header + body)
    print(digest(dest))


if __name__ == "__main__":
    os.umask(0o077)
    make(BASE / ("ten-" + sys.argv[1]))
