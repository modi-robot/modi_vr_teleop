"""Resolve a versioned MODI SDK release for the target, without importing ROS."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import zipfile


REPOSITORY = "modi-robot/modi_sdk"
SUPPORTED_ARCHES = ("x86_64", "arm64")
# The default SDK can be verified without an API request or GitHub account.
# Keep the exact release filenames and SHA-256 values from GitHub Releases.
PINNED = {
    ("0.0.11", "x86_64"): (
        "modi_sdk_0.0.11_linux_x86_64_e35c905.zip",
        "bf42afb86a69868b4d9421c7d20750b3db36328c5e866b42342169af1136c383"),
    ("0.0.11", "arm64"): (
        "modi_sdk_0.0.11_linux_arm64_e35c905.zip",
        "5a3932239864b09341f3cb20d5b160249deea06f37392df21063c86738f53883"),
}


def download(url, path):
    subprocess.run(["curl", "--fail", "--silent", "--show-error", "--location",
                    "--proto", "=https", "--connect-timeout", "15", "--max-time", "180",
                    "--retry", "2", "--output", str(path), url], check=True,
                   stderr=subprocess.PIPE, text=True)


def release_metadata(version, temp):
    path = temp / "release.json"
    try:
        download(f"https://api.github.com/repos/{REPOSITORY}/releases/tags/v{version}", path)
        return json.loads(path.read_text())["assets"]
    except subprocess.CalledProcessError as exc:
        if exc.returncode != 22:  # HTTP error, e.g. anonymous API rate limit
            raise

    # The public release page lists each filename and digest in the same item.
    page = temp / "assets.html"
    download(f"https://github.com/{REPOSITORY}/releases/expanded_assets/v{version}", page)
    prefix = re.escape(f'href="/{REPOSITORY}/releases/download/v{version}/')
    assets = []
    for item in page.read_text().split("</li>"):
        name = re.search(prefix + r'([^"/]+\.zip)"', item)
        digest = re.search(r"sha256:[0-9a-f]{64}\b", item)
        if name and digest:
            assets.append({"name": name[1], "digest": digest[0]})
    return assets


def release_asset(version, arch, temp):
    if (version, arch) in PINNED:
        return PINNED[version, arch]
    prefix = f"modi_sdk_{version}_linux_{arch}_"
    assets = [asset for asset in release_metadata(version, temp)
              if re.fullmatch(re.escape(prefix) + r"[0-9a-f]+\.zip", asset["name"])]
    if len(assets) != 1:
        raise ValueError(f"expected one {prefix}*.zip, found {len(assets)}")
    digest = assets[0].get("digest") or ""
    if not re.fullmatch(r"sha256:[0-9a-f]{64}", digest):
        raise ValueError("release asset has no SHA-256 digest")
    return assets[0]["name"], digest.split(":")[1]


def verify(root, version, arch):
    manifest = json.loads((root / "manifest.json").read_text())
    if (manifest["product"], manifest["version"], manifest["architecture"]) != (
            "modi_sdk", version, arch):
        raise ValueError(f"{root} does not match modi_sdk {version} for {arch}")
    dds_header = "include/modi_system_msgs/dds/modi_type_def.h"
    for path in ("share/modi_sdk/cmake/modi_sdkConfig.cmake", "lib/libmodi_sdk.so",
                 "lib/libmodi_dds.so", "lib/libmodi_logger.so", "lib/libmodi_rt.so",
                 "include/modi_sdk/robot_client.hpp", dds_header,
                 "include/modi_error_codes/robot/wbc.hpp"):
        if not (root / path).is_file():
            raise ValueError(f"incomplete SDK: missing {root / path}")
    # Older SDKs only support the gripper service. Teleop publishes this DDS type.
    if b"ToolGripperCommandArray" not in (root / dds_header).read_bytes():
        raise ValueError(f"SDK {version} lacks the required DDS type ToolGripperCommandArray")


def resolve(version, arch, cache, local):
    if not re.fullmatch(r"v?\d+\.\d+\.\d+", version) or arch not in SUPPORTED_ARCHES:
        raise ValueError(f"invalid SDK version or architecture: {version} {arch}")
    version = version.lstrip("v")
    root = Path(local).resolve() if local else Path(cache) / f"modi_sdk-{version}-{arch}"
    if local or root.exists():
        verify(root, version, arch)
        return root

    root.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root.parent) as directory:
        temp = Path(directory)
        name, expected = release_asset(version, arch, temp)
        archive = temp / name
        download(f"https://github.com/{REPOSITORY}/releases/download/v{version}/{name}", archive)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != expected:
            raise ValueError(f"SHA-256 mismatch for {name}")
        with zipfile.ZipFile(archive) as sdk:
            sdk.extractall(temp)
        unpacked = archive.with_suffix("")
        verify(unpacked, version, arch)
        unpacked.rename(root)
    return root


if __name__ == "__main__":
    try:
        print(resolve(*sys.argv[1:]))
    except (KeyError, OSError, ValueError, subprocess.CalledProcessError, zipfile.BadZipFile) as exc:
        error = str(exc)
        if isinstance(exc, subprocess.CalledProcessError):
            error = (f"{exc.stderr.strip()} ({exc.cmd[-1]}). For offline use, "
                     "set -DMODI_SDK_ROOT to the extracted directory containing manifest.json.")
        sys.exit(f"MODI SDK: {error}")
