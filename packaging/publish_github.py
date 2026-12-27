"""PhysForge 를 GitHub 에 올립니다 (코드·문서 + 버전 태그). 사용자가 직접 실행합니다.

  python packaging/publish_github.py --dry-run          # 미리 확인만 (아무것도 만들거나 올리지 않음)
  python packaging/publish_github.py                    # 확인을 받아 가며 올리기
  python packaging/publish_github.py --release-files    # 릴리스만: release/ 의 파일을 직접 올리기

하는 일
  1. 로컬 main (또는 --source 로 준 커밋)의 내용으로 GitHub 용 커밋 하나를 만듭니다. 작업 폴더는 건드리지 않습니다.
     내부 작업 메모(모든 폴더의 CLAUDE.md·AGENTS.md, reports, docs/handoff)는 빼고, 금지 문구 목록
     (packaging/publish_banned.local.txt, 올라가지 않는 파일)에 걸리는 내용이 있으면 멈춥니다.
     커밋과 태그에는 GitHub 계정 이름과 GitHub 의 가림 주소만 적습니다 (이 PC 의 git 이름·이메일은 쓰지 않음). GitHub main 의 마지막 커밋 위에 이어 붙입니다.
     (--replace-history 면 첫 커밋 위에 새로 만들어 예전 기록을 바꿉니다. 지워야 할 때만)
  2. [확인 후] GitHub main 에 올립니다.
  3. [확인 후] 버전 태그 v<버전> 을 올립니다. 그러면 GitHub Actions(.github/workflows/release.yml)가
     윈도우판과 리눅스판을 만들어 릴리스에 함께 올립니다. 이 PC 에서 만들 필요가 없습니다.

--release-files 는 Actions 를 쓰지 않을 때: 두 운영체제에서 packaging/build_release.py 로 만든 파일을 release/ 한곳에
모아 놓고 실행합니다. 두 버전이 다 없으면 멈춥니다. (Actions 도 마지막에 이 명령을 씁니다)
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import build_release  # noqa: E402

PRIVATE = ["reports", "docs/handoff", *(f":(glob)**/{name}" for name in build_release.NOTES)]
BANNED = HERE / "publish_banned.local.txt"


def git(*args, env=None, check=True, data=None) -> str:
    r = subprocess.run(["git", "-C", str(ROOT), *args], env=dict(os.environ, **(env or {})), input=data,
                       capture_output=True, text=True, encoding="utf-8")
    if check and r.returncode != 0:
        raise SystemExit(f"git {' '.join(args)} 실패 (코드 {r.returncode}): {r.stderr.strip()}")
    return r.stdout.strip() if r.returncode == 0 else ""


def public_tree(source: str, first_commit: str = "") -> str:
    """The tree to show: the source commit without the private notes. The work folder stays as it is."""
    with tempfile.TemporaryDirectory() as tmp:
        env = {"GIT_INDEX_FILE": str(Path(tmp) / "index")}
        git("read-tree", source, env=env)
        git("rm", "--cached", "-r", "-q", "--ignore-unmatch", *PRIVATE, env=env)
        ignore = git("show", f"{source}:.gitignore")
        if first_commit:
            ignore = (f"# PhysForge (Python)\n{ignore}\n\n# from the repository's initial .gitignore\n"
                      + git("show", f"{first_commit}:.gitignore", check=False)).rstrip()
        blob = git("hash-object", "-w", "--stdin", data=ignore + "\n")
        git("update-index", "--add", "--cacheinfo", f"100644,{blob},.gitignore", env=env)
        return git("write-tree", env=env)


def banned_phrases(listed: Path):
    """The phrases that must not be published; None when there is no list."""
    if not listed.exists():
        return None
    phrases = [line.strip() for line in listed.read_text(encoding="utf-8-sig").splitlines()]
    return [p for p in phrases if p and not p.startswith("#")]


def banned_hits(tree: str, listed: Path):
    """Lines of the tree (for a picture or another binary file: its name) with a phrase that must not be
    published; None when there is no list. Compressed contents are not unpacked."""
    phrases = banned_phrases(listed)
    if not phrases:
        return phrases
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "phrases"
        f.write_text("\n".join(phrases) + "\n", encoding="utf-8")
        r = subprocess.run(["git", "-C", str(ROOT), "grep", "-i", "-n", "-F", "-f", str(f), tree],
                           capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode not in (0, 1):
        raise SystemExit(f"금지 문구를 확인하지 못했습니다: {r.stderr.strip()}")
    return r.stdout.splitlines()


def hidden_identity() -> dict:
    """The GitHub account with the address that GitHub gives out instead of the real one."""
    r = subprocess.run(["gh", "api", "user", "--jq", '"\\(.login) \\(.id)+\\(.login)@users.noreply.github.com"'],
                       capture_output=True, text=True, encoding="utf-8")
    if r.returncode != 0 or len(r.stdout.split()) != 2:
        raise SystemExit("GitHub 계정을 확인하지 못했습니다. gh auth status 로 로그인을 확인하세요.")
    name, address = r.stdout.split()
    return {f"GIT_{who}_{what}": value for who in ("AUTHOR", "COMMITTER") for what, value in (("NAME", name), ("EMAIL", address))}


def ask(question: str, yes: bool) -> bool:
    return yes or input(f"{question} (y/N) ").strip().lower() == "y"


def release(version: str, repo: str, yes: bool, dry_run: bool = False):
    folder = build_release.RELEASE
    missing = [n for n in build_release.release_files(version) if not (folder / n).exists()]
    if missing:
        raise SystemExit("release 폴더에 없는 파일이 있어 멈춥니다 (릴리스에는 윈도우판과 리눅스판이 모두 있어야 합니다):\n  "
                         + "\n  ".join(missing) + "\n각 운영체제에서 packaging/build_release.py 로 만드세요.")
    notes = ROOT / "docs" / "RELEASE_NOTES.md"
    text = notes.read_text(encoding="utf-8").lower()
    found = [p for p in banned_phrases(BANNED) or [] if p.lower() in text]
    if found:
        raise SystemExit(f"릴리스 글(docs/RELEASE_NOTES.md)에 올리면 안 되는 문구가 {len(found)}개 있어 멈춥니다: " + ", ".join(found))
    if dry_run:
        print(f"릴리스 v{version} 에 올릴 파일: " + ", ".join(build_release.release_files(version)) + ", SHA256SUMS.txt\n"
              "--dry-run: 여기서 멈춥니다 (릴리스를 만들거나 바꾸지 않음).")
        return
    build_release.checksums()
    files = [str(folder / n) for n in [*build_release.release_files(version), "SHA256SUMS.txt"]]
    tag = f"v{version}"
    if subprocess.run(["gh", "release", "view", tag, "--repo", repo], capture_output=True).returncode == 0:
        if not ask(f"릴리스 {tag} 이(가) 이미 있습니다. 파일을 새것으로 바꿀까요?", yes):
            return
        cmd = ["gh", "release", "upload", tag, *files, "--repo", repo, "--clobber"]
    else:
        if not ask(f"릴리스 {tag} 을(를) 만들까요?", yes):
            return
        cmd = ["gh", "release", "create", tag, *files, "--repo", repo, "--verify-tag",
               "--title", f"PhysForge {version}", "--notes-file", str(notes)]
    if subprocess.run(cmd).returncode != 0:
        raise SystemExit("릴리스를 올리지 못했습니다. gh auth status 로 로그인을 확인하세요.")
    print(f"릴리스 완료: https://github.com/{repo}/releases/tag/{tag}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default="main")
    ap.add_argument("--remote", default="github")
    ap.add_argument("--repo", default="Onbeom/physforge")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--replace-history", action="store_true")
    ap.add_argument("--release-files", action="store_true")
    ap.add_argument("--yes", action="store_true", help="묻지 않음 (GitHub Actions 용)")
    a = ap.parse_args()
    if a.release_files:
        release(build_release.__version__, a.repo, a.yes, a.dry_run)
        return

    version = re.search(r'__version__\s*=\s*"([^"]+)"', git("show", f"{a.source}:physforge/__init__.py")).group(1)
    tag = f"v{version}"
    print(f"== PhysForge {version} 을(를) {a.repo} 에 올립니다 (원본: {a.source} {git('rev-parse', '--short', a.source)})")
    if git("diff", "--name-only", "HEAD") and a.source in ("main", "HEAD"):
        print("주의: 커밋하지 않은 변경은 올라가지 않습니다.")
    git("fetch", "--prune", a.remote)        # without --force: a tag that differs is not silently replaced
    tip = git("rev-parse", "--verify", "--quiet", f"{a.remote}/main", check=False)
    first = git("rev-list", "--max-parents=0", tip).splitlines()[-1] if tip else ""
    tree = public_tree(a.source, first)
    hits = banned_hits(tree, BANNED)
    if hits:
        print("올리면 안 되는 문구가 남아 있어 멈춥니다:")
        raise SystemExit("\n".join("  " + h for h in hits))
    if hits is None:
        print("경고: 금지 문구 목록 파일이 없어 검사를 건너뜁니다.")
    names = git("ls-tree", "-r", "--name-only", tree).splitlines()
    print(f"올릴 파일 {len(names)}개: " + ", ".join(sorted({n.split('/')[0] for n in names})))
    identity = hidden_identity()
    print(f"커밋에 적히는 이름과 주소: {identity['GIT_AUTHOR_NAME']} <{identity['GIT_AUTHOR_EMAIL']}>")
    same = bool(tip) and git("rev-parse", f"{tip}^{{tree}}") == tree
    taken = git("ls-remote", "--tags", a.remote, f"refs/tags/{tag}")
    if same:
        print("GitHub main 과 내용이 같습니다. 코드는 올릴 것이 없습니다.")
    if taken:
        print(f"태그 {tag} 은(는) GitHub 에 이미 있습니다. 새 릴리스를 내려면 버전을 올리세요.")
    if a.dry_run:
        print("--dry-run: 여기서 멈춥니다 (커밋·태그·업로드 없음).")
        return

    commit = tip
    if not same:
        parent = first if a.replace_history else tip
        commit = git("commit-tree", tree, *(["-p", parent] if parent else []), "-m", f"PhysForge {version}", env=identity)
        git("update-ref", "refs/heads/publish", commit)
        what = "강제로 바꿀까요? 예전 기록은 main 에서 사라집니다" if a.replace_history else "올릴까요?"
        if not ask(f"GitHub main 에 커밋 {commit[:7]} 을(를) {what}", a.yes):
            return
        git("push", *(["--force"] if a.replace_history else []), a.remote, "publish:main")
        print("main 올리기 완료")
    if taken or not ask(f"태그 {tag} 을(를) 올려 윈도우판·리눅스판 릴리스를 만들까요? (GitHub Actions 가 만듭니다)", a.yes):
        return
    git("tag", "-f", "-a", tag, commit, "-m", f"PhysForge {version}", env=identity)
    git("push", a.remote, f"refs/tags/{tag}")
    print(f"태그를 올렸습니다. 만드는 과정: https://github.com/{a.repo}/actions\n"
          f"끝나면(약 10분): https://github.com/{a.repo}/releases/tag/{tag}")


if __name__ == "__main__":
    main()
