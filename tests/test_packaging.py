"""The release scripts, as far as they can be checked without building the programs."""
import importlib.util
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGING = ROOT / "packaging"


def load(name):
    sys.path.insert(0, str(PACKAGING))
    try:
        spec = importlib.util.spec_from_file_location(name, PACKAGING / f"{name}.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.remove(str(PACKAGING))


@unittest.skipUnless((PACKAGING / "build_release.py").exists(), "packaging/ is not here")
class ReleaseFiles(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.build = load("build_release")
        root = Path(self.tmp.name)
        self.build.ROOT, self.build.DIST, self.build.RELEASE = root, root / "dist" / "PhysForge", root / "release"
        (root / "build").mkdir()
        (self.build.DIST / "_internal").mkdir(parents=True)
        shutil.copy2(ROOT / "LICENSE", root / "LICENSE")

    def test_working_notes_are_not_shipped(self):
        root = self.build.ROOT
        for name in ("docs/USE.md", "docs/AGENTS.md", "docs/handoff/a.md", "examples/a.json", "examples/x/CLAUDE.md", "README.md", "MECHANICS.md"):
            (root / name).parent.mkdir(parents=True, exist_ok=True)
            (root / name).write_text("text", encoding="utf-8")
        self.build.copy_extras()
        got = {p.relative_to(self.build.DIST).as_posix() for p in self.build.DIST.rglob("*") if p.is_file()}
        self.assertEqual(got, {"docs/USE.md", "examples/a.json", "README.md", "MECHANICS.md", "LICENSE"})

    @unittest.skipUnless(sys.platform.startswith("linux") and shutil.which("gcc"), "makes small libraries")
    def test_the_picture_reader_and_its_gpl_library_are_left_out(self):
        libs = self.build.DIST / "_internal" / "ocp.libs"
        libs.mkdir()

        def library(name, source, *needs):
            subprocess.run(["gcc", "-shared", "-fPIC", f"-Wl,-soname,{name}", "-o", libs / name, "-x", "c", "-", "-x", "none",
                            *(libs / n for n in needs)], input=source, text=True, check=True)
        library("libjbig-1.so.0", "int jbig(void) { return 1; }")
        library("libpng-1.so.0", "int png(void) { return 2; }")
        library("libfreeimage-1.so.3", "int jbig(void); int png(void); int FreeImage_Load(void) { return jbig() + png(); }",
                "libjbig-1.so.0", "libpng-1.so.0")
        library("libTKService-1.so.7", "int FreeImage_Load(void); int png(void); int picture(void) { return FreeImage_Load(); }"
                " int own(void) { return png(); }", "libfreeimage-1.so.3", "libpng-1.so.0")
        for name in ("libjbig-1.so.0", "libpng-1.so.0"):
            (libs.parent / name).symlink_to(f"ocp.libs/{name}")
        self.assertRaises(SystemExit, self.build.check_gpl)
        self.build.empty_picture_reader()
        self.build.check_gpl()
        self.assertEqual({p.name for p in libs.iterdir()}, {"libpng-1.so.0", "libfreeimage-1.so.3", "libTKService-1.so.7"})
        self.assertEqual({p.name for p in libs.parent.iterdir()}, {"ocp.libs", "libpng-1.so.0"})     # no dead links
        r = subprocess.run([sys.executable, "-c", "import ctypes, os, sys; k = ctypes.CDLL(sys.argv[1], mode=os.RTLD_NOW);"
                            " print(k.picture(), k.own())", str(libs / "libTKService-1.so.7")],
                           env=dict(os.environ, LD_LIBRARY_PATH=str(libs)), capture_output=True, text=True)
        self.assertEqual(r.stdout.split(), ["0", "2"], r.stderr)

    def test_the_owner_of_a_file_that_was_moved_aside(self):
        from unittest import mock
        said = "diversion by libreadline8t64 from: /lib/a.so\ndiversion by libreadline8t64 to: /lib/a.so.x\nlibreadline8t64:amd64: /lib/a.so\n"
        with mock.patch.object(self.build.subprocess, "run", return_value=mock.Mock(stdout=said)):
            self.assertEqual(self.build._packages_of([Path("/lib/a.so")]), {"libreadline8t64"})

    def test_every_package_comes_with_its_license(self):
        from importlib import metadata
        from unittest import mock
        root, info = self.build.ROOT, Path(self.tmp.name) / "lib" / "dummy.dist-info"
        (root / "docs").mkdir()
        (root / "docs" / "THIRD_PARTY_NOTICES.md").write_text("notices", encoding="utf-8")
        info.mkdir(parents=True)
        for name, text, good in (("AUTHORS", "somebody " * 50, False), ("LICENSE", "", False), ("LICENSE", " " * 500, False), ("LICENSE", "You may use it. " * 50, True)):
            (info / name).write_text(text, encoding="utf-8")
            dist = mock.Mock(version="1.0", files=[Path("dummy.dist-info") / name], locate_file=lambda f: info.parent / f)
            with mock.patch.object(self.build, "BUNDLED_DISTS", ["dummy"]), mock.patch.object(self.build, "WINDOWS", True), \
                    mock.patch.object(metadata, "distribution", return_value=dist):
                if good:
                    self.build.collect_licenses()
                    with mock.patch.object(self.build, "SAME_LICENSE", {"dummy": [("other", "LGPL")]}), \
                            mock.patch.object(metadata, "files", return_value=[mock.MagicMock(
                                locate=lambda: root / "docs" / "THIRD_PARTY_NOTICES.md", __str__=lambda _: "other.dist-info/LGPL")]) as files:
                        files.return_value[0].name = "LGPL"
                        self.assertRaises(SystemExit, self.build.collect_licenses)       # its own text does not make up for it
                else:
                    self.assertRaises(SystemExit, self.build.collect_licenses)

    def test_motion_does_not_ask_for_the_drawing_part_of_mujoco(self):
        """It is not in the programs: a MUJOCO_GL set for another program must not make MuJoCo look for it (R31)."""
        for set_by_user in ({}, {"MUJOCO_GL": "glfw"}, {"MUJOCO_GL": "egl"}):
            env = {k: v for k, v in os.environ.items() if k != "MUJOCO_GL"} | set_by_user
            r = subprocess.run([sys.executable, "-c", "import os, runpy, sys; runpy.run_path(sys.argv[1]); print(os.environ['MUJOCO_GL'])",
                                str(PACKAGING / "rthook_mujoco.py")], env=env, capture_output=True, text=True)
            self.assertEqual(r.stdout.strip(), "disable", r.stderr)

    def test_both_systems_are_in_a_release(self):
        names = self.build.release_files("1.2.3")
        self.assertEqual(sum("win64" in n for n in names), 2)
        self.assertEqual(sum("linux" in n for n in names), 2)
        self.assertTrue(all("1.2.3" in n for n in names))

    def test_checksums_list_what_is_there(self):
        self.build.RELEASE.mkdir()
        first, *_, last = self.build.release_files()
        (self.build.RELEASE / first).write_bytes(b"windows")
        (self.build.RELEASE / last).write_bytes(b"linux")
        (self.build.RELEASE / "PhysForge-0.0.1-setup-win64.exe").write_bytes(b"old")
        self.build.checksums()
        text = (self.build.RELEASE / "SHA256SUMS.txt").read_text(encoding="utf-8")
        self.assertEqual({line.split("  ")[1] for line in text.splitlines()}, {first, last})
        self.assertTrue(all(re.fullmatch(r"[0-9a-f]{64}  \S+", line) for line in text.splitlines()))

    @unittest.skipUnless(sys.platform == "linux" and shutil.which("dpkg-deb") and shutil.which("ldd"), "needs dpkg-deb")
    def test_linux_package_and_archive(self):
        for name in ("PhysForge", "PhysForgeCLI"):
            shutil.copy2("/bin/true", self.build.DIST / name)
        (self.build.DIST / "_internal" / "data.txt").write_text("x", encoding="utf-8")
        old = os.umask(0o077)                # a builder with a strict umask makes the same package
        try:
            out = self.build.deb()
            archive = self.build.portable()
        finally:
            os.umask(old)
        control = subprocess.run(["dpkg-deb", "--field", str(out)], capture_output=True, text=True).stdout
        self.assertIn("Package: physforge\n", control)
        self.assertRegex(control, r"Depends: libc6 \(>= [\d.]+\)")
        self.assertNotIn("@gmail", control)
        listed = subprocess.run(["dpkg-deb", "--contents", str(out)], capture_output=True, text=True).stdout
        rows = {line.split()[5]: line.split()[:2] for line in listed.splitlines()}
        self.assertEqual(rows["./opt/physforge/PhysForge"], ["-rwxr-xr-x", "root/root"])
        self.assertEqual(rows["./opt/physforge/_internal/data.txt"], ["-rw-r--r--", "root/root"])
        self.assertEqual(rows["./opt/physforge/"], ["drwxr-xr-x", "root/root"])
        self.assertIn("./usr/share/applications/physforge.desktop", rows)
        self.assertIn("./usr/bin/physforge -> /opt/physforge/PhysForge", listed)
        with tarfile.open(archive) as z:
            info = z.getmember("PhysForge/PhysForge")
            self.assertEqual((info.uid, info.uname, bool(info.mode & 0o100)), (0, "root", True))

    def test_versions_agree(self):
        from physforge import __version__
        self.assertIn(f'#define AppVersion "{__version__}"', (PACKAGING / "physforge.iss").read_text(encoding="utf-8-sig"))
        self.assertIn(f"'{__version__}'", (PACKAGING / "version_info.txt").read_text(encoding="utf-8"))
        self.assertIn(__version__, (ROOT / "docs" / "RELEASE_NOTES.md").read_text(encoding="utf-8").splitlines()[0])


@unittest.skipUnless(shutil.which("git") and (PACKAGING / "publish_github.py").exists(), "needs git and packaging/")
class Publishing(unittest.TestCase):
    """publish_github.py against a throw-away repository with a throw-away remote."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        top = Path(self.tmp.name)
        self.repo, self.remote = top / "app", top / "remote.git"
        if os.name == "nt":
            self.skipTest("the stand-in for gh is a shell script")
        (top / "tools").mkdir()
        (top / "tools" / "gh").write_text('#!/bin/sh\n[ "$1 $2" = "api user" ] && echo "Somebody 7+Somebody@users.noreply.github.com"\n', encoding="utf-8")
        (top / "tools" / "gh").chmod(0o755)
        self.env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        self.env.update(GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.invalid", GIT_COMMITTER_NAME="t",
                        GIT_COMMITTER_EMAIL="t@example.invalid", GIT_CONFIG_GLOBAL=os.devnull,
                        PATH=f"{top / 'tools'}{os.pathsep}{self.env['PATH']}")
        for name, text in {"physforge/__init__.py": '__version__ = "9.8.7"\n', ".gitignore": "x\n", "CLAUDE.md": "private\n",
                           "docs/handoff/state.md": "private\n", "docs/USE.md": "words\n", "reports/r.md": "private\n"}.items():
            (self.repo / name).parent.mkdir(parents=True, exist_ok=True)
            (self.repo / name).write_text(text, encoding="utf-8")
        shutil.copytree(PACKAGING, self.repo / "packaging", ignore=shutil.ignore_patterns("*.local.txt", "__pycache__"))
        self.git("init", "-q", "-b", "main")
        self.git("init", "-q", "--bare", "-b", "main", str(self.remote))
        self.git("remote", "add", "github", str(self.remote))
        self.git("add", ".gitignore")        # the repository was made on GitHub with a first commit of its own
        self.git("commit", "-q", "-m", "made there")
        self.git("push", "-q", "github", "main")
        self.git("update-ref", "-d", "HEAD")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "first")
        self.before = self.git("ls-remote", "github")

    def git(self, *args):
        r = subprocess.run(["git", "-C", str(self.repo), *args], env=self.env, capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        return r.stdout.strip()

    def publish(self, *args, answers=""):
        return subprocess.run([sys.executable, str(self.repo / "packaging" / "publish_github.py"), *args], env=self.env,
                              input=answers, capture_output=True, text=True, encoding="utf-8")

    def test_private_notes_stay_and_every_step_is_asked(self):
        r = self.publish("--dry-run")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.git("ls-remote", "github"), self.before)
        r = self.publish(answers="n\n")
        self.assertEqual((r.returncode, self.git("ls-remote", "github")), (0, self.before), r.stderr)
        r = self.publish(answers="y\nn\n")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertNotIn("refs/tags", self.git("ls-remote", "github"))
        shown = self.git("ls-tree", "-r", "--name-only", "github/main").splitlines()
        self.assertIn("docs/USE.md", shown)
        self.assertFalse([n for n in shown if n.startswith(("CLAUDE", "AGENTS", "reports", "docs/handoff"))])
        r = self.publish(answers="y\n")      # nothing new in main: only the tag is left
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("refs/tags/v9.8.7", self.git("ls-remote", "github"))
        self.assertEqual(self.git("status", "--porcelain"), "")
        self.assertEqual(self.git("log", "-1", "--format=%an %ae %cn %ce", "github/main"),
                         "Somebody 7+Somebody@users.noreply.github.com Somebody 7+Somebody@users.noreply.github.com")
        self.assertEqual(self.git("for-each-ref", "--format=%(taggername) %(taggeremail)", "refs/tags/v9.8.7"),
                         "Somebody <7+Somebody@users.noreply.github.com>")
        r = self.publish()                   # a published version is never replaced
        self.assertIn("이미 있습니다", r.stdout)

    def test_a_new_empty_repository_gets_no_old_history(self):
        self.assertEqual(self.publish("--yes").returncode, 0)
        new = self.remote.with_name("new.git")
        self.git("init", "-q", "--bare", "-b", "main", str(new))
        self.git("remote", "set-url", "github", str(new))
        r = self.publish("--yes")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.git("--git-dir", str(new), "log", "--all", "--format=%ae"), "7+Somebody@users.noreply.github.com")
        self.assertIn("refs/tags/v9.8.7", self.git("ls-remote", "github"))

    def test_banned_phrases_stop_it(self):
        listed = self.repo / "packaging" / "publish_banned.local.txt"
        listed.write_text("# comment\n  WORDS  \n", encoding="utf-8")
        r = self.publish("--yes")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("docs/USE.md", r.stderr)
        self.assertEqual(self.git("ls-remote", "github"), self.before)

    def test_notes_in_any_folder_and_binary_files(self):
        (self.repo / "docs" / "AGENTS.md").write_text("private\n", encoding="utf-8")
        (self.repo / "physforge" / "CLAUDE.md").write_text("private\n", encoding="utf-8")
        (self.repo / "docs" / "MY_CLAUDE.md").write_text("a document\n", encoding="utf-8")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "notes")
        r = self.publish(answers="y\nn\n")
        self.assertEqual(r.returncode, 0, r.stderr)
        shown = self.git("ls-tree", "-r", "--name-only", "github/main").splitlines()
        self.assertEqual([n for n in shown if n.endswith(("CLAUDE.md", "AGENTS.md"))], ["docs/MY_CLAUDE.md"])
        (self.repo / "docs" / "a.bin").write_bytes(b"\0some SECRET phrase\0")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "binary")
        (self.repo / "packaging" / "publish_banned.local.txt").write_text("secret phrase\n", encoding="utf-8")
        r = self.publish("--yes")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("docs/a.bin", r.stderr)

    def test_release_files_preview_and_text(self):
        """A preview changes nothing, also where the release exists; the text is checked before it goes out."""
        build, log, tools = load("build_release"), Path(self.tmp.name) / "gh.log", Path(self.tmp.name) / "tools"
        (self.repo / "release").mkdir()
        for name in build.release_files("9.8.7"):
            (self.repo / "release" / name).write_bytes(b"x")
        (self.repo / "docs" / "RELEASE_NOTES.md").write_text("Some Words\n", encoding="utf-8")
        (tools / "gh").write_text(f'#!/bin/sh\necho "$@" >> "{log}"\n', encoding="utf-8")
        r = self.publish("--release-files", "--dry-run", "--yes")
        self.assertEqual((r.returncode, log.exists()), (0, False), r.stderr)
        listed = self.repo / "packaging" / "publish_banned.local.txt"
        listed.write_text("some words\n", encoding="utf-8")
        r = self.publish("--release-files", "--yes")
        self.assertNotEqual(r.returncode, 0)
        self.assertFalse(log.exists())
        listed.unlink()
        self.assertEqual(self.publish("--release-files", "--yes").returncode, 0)
        self.assertIn("release upload v9.8.7", log.read_text(encoding="utf-8"))

    def test_a_release_needs_both_systems(self):
        (self.repo / "release").mkdir()
        (self.repo / "release" / "PhysForge-9.8.7-setup-win64.exe").write_bytes(b"x")
        r = self.publish("--release-files", "--yes", "--repo", "nobody/nothing")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("linux-amd64.deb", r.stderr)


if __name__ == "__main__":
    unittest.main()
