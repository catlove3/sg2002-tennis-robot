"""Signed updates of the paired controller. Does not start a trial."""
from pit import CARD, HERE, require, sha
import re
import os
import stat

KEY = CARD / "prelim-signing.key"


def private_key(create=False):
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

    if create and not KEY.exists():
        fd = os.open(KEY, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "wb") as out:
            out.write(Ed25519PrivateKey.generate().private_bytes_raw())
            out.flush()
            os.fsync(out.fileno())
    require(stat.S_ISREG(KEY.lstat().st_mode) and KEY.stat().st_mode & 0o077 == 0, "签名密钥权限不正确")
    return Ed25519PrivateKey.from_private_bytes(KEY.read_bytes())


def build_image(build_id):
    from stage import verify_elf
    require(re.fullmatch("[a-z0-9][a-z0-9-]+", build_id), "构建编号无效")
    b = HERE/"runs"/build_id
    require(b.resolve().parent == (HERE/"runs").resolve(), "构建目录无效")
    require((b/"out/return_code").read_text().strip() == "0" and "PASS_R09" in (b/"build.log").read_text()
            and "PASS_TARGET" in (b/"target.log").read_text(), "构建或测试未完成")
    checks = {name:h for h,name in (r.split() for r in (b/"out/bin.sha256").read_text().splitlines())}
    data=(b/"out/prelim").read_bytes()
    require(len(data) <= 4194304 and checks["prelim"]==sha(data) and data[-16:-8]==b"AKARSR09","程序摘要或版本不匹配")
    verify_elf(data)
    return int.from_bytes(data[-8:],"big"), data


def version(c):
    hint, rev, h = c.request("H").split()
    require(hint=="prelim" and rev.isdecimal() and re.fullmatch("[0-9a-f]{64}",h), "车端版本回读失败")
    return int(rev),h


def update(c, build_id=None):
    previous, base=version(c)
    if build_id is None:
        build_id=(CARD/"prelim-release").read_text().strip()
    rev, data=build_image(build_id)
    h=sha(data)
    if (previous,base)==(rev,h):
        print("已是当前发布的版本",build_id)
        return build_id,rev,h
    require(rev>previous, "已拒绝旧版本或重复版本")
    sig=private_key().sign(f"AKARS-PRELIM-1\n{base}\n{h}\n".encode())
    print("正在传输签名程序",build_id,flush=True)
    result=c.request("F",base,sig+data)
    require(result==f"prelim {rev} {h}\n" and version(c)==(rev,h),"更新结果待查，请按 V 核对")
    print("更新已生效，未启动任务",build_id,h)
    return build_id,rev,h


def publish(build_id):
    """Select a tested build locally for the paired console's U action."""
    revision, data = build_image(build_id)
    current = CARD/"prelim-release"
    if current.exists():
        last = current.read_text().strip()
        if last != build_id:
            require(build_image(last)[0] < revision, "只能发布更高版本")
    tmp = current.with_name(".publish-" + str(os.getpid()))
    with tmp.open("x") as f:
        f.write(build_id+"\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, current)
    print("本机已选中", build_id, revision, sha(data))


if __name__ == "__main__":
    import argparse
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build")
    publish(parser.parse_args().build)
