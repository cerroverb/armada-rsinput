#!/usr/bin/env python3
"""Build rsinput.ko for recent Armada images and write the index the devices read.

Usage: update-index.py ARMADA_DIR OLD_INDEX OUT_DIR

ARMADA_DIR is a clone of armada-os/armada with the image branches as origin/<branch>
and cerroverb/armada's PR branches as fork/<branch>. OLD_INDEX is the index.json of the
current release (may be missing). Modules already built for the same kernel tree and
patches are reused. New ones are written to OUT_DIR as rsinput-<key>.ko next to
OUT_DIR/index.json. A device looks up the commit in its IMAGE_VERSION under "images".
"""
import hashlib, json, os, subprocess, sys

# Armada builds Preview (tag testing) from main and promotes those images to Beta and
# Stable (.github/workflows/build.yml), so main's commits cover every channel.
IMAGE_BRANCHES = ("main",)
COMMITS_PER_BRANCH = 300
PR_BRANCHES = ("rsinput-report-rate", "direct-controller-mode")
SERIES = "packages/kernel/patches/series"
MAX_BUILDS_PER_RUN = 4
# Rebased copies of PR patches made by the repair step of the workflow.

armada, old_index_path, out_dir = sys.argv[1:4]
here = os.path.dirname(os.path.abspath(__file__))
REPAIR_DIR = os.path.join(here, "repairs")


def git(*args):
    return subprocess.run(["git", "-C", armada, *args], check=True, capture_output=True, text=True).stdout


def series_names(ref):
    return [line.split("#")[0].split()[0] for line in git("show", f"{ref}:{SERIES}").splitlines()
            if line.split("#")[0].strip()]


def pr_patches():
    """Patch name -> content for the patches each PR branch adds to Armada's series."""
    patches = {}
    for branch in PR_BRANCHES:
        ref = f"fork/{branch}"
        base = git("merge-base", "origin/main", ref).strip()
        for name in set(series_names(ref)) - set(series_names(base)):
            patches[name] = git("show", f"{ref}:packages/kernel/patches/{name}")
    return patches


def sha256(text):
    return hashlib.sha256(text.encode()).hexdigest()


def apply_repairs(patches):
    """Swaps in repairs/<name> for a PR patch whose text matches repairs/<name>.from, the sha256 of the
    PR patch it was made from. A repair whose PR patch has changed since is stale and is deleted."""
    repaired = dict(patches)
    if not os.path.isdir(REPAIR_DIR):
        return repaired
    for entry in sorted(os.listdir(REPAIR_DIR)):
        if not entry.endswith(".patch"):
            continue
        path = os.path.join(REPAIR_DIR, entry)
        with open(path + ".from") as f:
            source = f.read().strip()
        if entry in patches and sha256(patches[entry]) == source:
            with open(path) as f:
                repaired[entry] = f.read()
            print(f"repaired patch used: {entry}")
        else:
            os.remove(path)
            os.remove(path + ".from")
            print(f"stale repair removed: {entry}")
    return repaired


def write_patches(directory, texts):
    os.makedirs(directory, exist_ok=True)
    for name, text in texts.items():
        with open(os.path.join(directory, name), "w") as f:
            f.write(text)


pr_texts = pr_patches()
# The PR patches as the branches hold them, for the repair step to compare against.
write_patches(os.path.join(out_dir, "pr-patches"), pr_texts)
patches = apply_repairs(pr_texts)
# This repository's own patches (patches/), applied after the PR patches by name order.
LOCAL_PATCH_DIR = os.path.join(here, "patches")
for name in sorted(os.listdir(LOCAL_PATCH_DIR)):
    if name in patches:
        sys.exit(f"patches/{name} has the name of a PR patch")
    with open(os.path.join(LOCAL_PATCH_DIR, name)) as f:
        patches[name] = f.read()
patch_dir = os.path.join(out_dir, "patches")
write_patches(patch_dir, patches)
patch_hash = hashlib.sha256("".join(n + patches[n] for n in sorted(patches)).encode()).hexdigest()

# The parts of packages/kernel that can change the module. Device trees and notes cannot.
KERNEL_INPUTS = ("BASE.env", "build.sh", "config", "patches", "scripts")


def kernel_inputs(commit):
    """Object ids of the module-relevant packages/kernel parts, "" when the commit has none."""
    result = subprocess.run(["git", "-C", armada, "rev-parse",
                             *(f"{commit}:packages/kernel/{part}" for part in KERNEL_INPUTS)],
                            capture_output=True, text=True)
    # Older commits carry no packages/kernel, so their images have no kernel built here.
    return " ".join(result.stdout.split()) if result.returncode == 0 else ""


images = {}
for branch in IMAGE_BRANCHES:
    for commit in git("rev-list", f"--max-count={COMMITS_PER_BRANCH}", f"origin/{branch}").split():
        tree = kernel_inputs(commit)
        if tree:
            images[commit] = (hashlib.sha256((tree + patch_hash).encode()).hexdigest()[:16], tree)

try:
    with open(old_index_path) as f:
        old_index = json.load(f)
except FileNotFoundError:
    old_index = {}
old_modules = old_index.get("modules", {})
# Kernels that failed to build before. Older kernels can need an older toolchain than
# Fedora 44, so they are recorded once and not retried.
failed = old_index.get("failed", {})
newest_key = next(iter(images.values()))[0]

modules, builds = {}, 0
# Newest commits first, so the kernels devices are most likely to run get built first.
for commit, (key, tree) in images.items():
    if key in modules or key in failed:
        continue
    if key in old_modules:
        modules[key] = old_modules[key]
        continue
    if builds == MAX_BUILDS_PER_RUN:
        continue
    builds += 1
    ko = os.path.join(out_dir, f"rsinput-{key}.ko")
    try:
        subprocess.run([os.path.join(here, "build-module.sh"), armada, commit, patch_dir, ko], check=True)
    except subprocess.CalledProcessError:
        # The newest kernel is the one devices update to, so its failure fails the run.
        if key == newest_key:
            # The repair step rebuilds this commit with try-build.sh.
            with open(os.path.join(out_dir, "newest-commit"), "w") as f:
                f.write(commit + "\n")
            raise
        print(f"build failed for {commit} ({key}), recorded and skipped from now on")
        failed[key] = commit
        continue
    with open(ko, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    vermagic = subprocess.run(["modinfo", "-F", "vermagic", ko], check=True, capture_output=True, text=True).stdout.strip()
    modules[key] = {"sha256": digest, "vermagic": vermagic, "kernel_tree": tree, "patches": sorted(patches)}

current_keys = {key for key, _ in images.values()}
index = {
    "images": {commit: key for commit, (key, _) in images.items() if key in modules},
    "modules": modules,
    "failed": {key: commit for key, commit in failed.items() if key in current_keys},
}
with open(os.path.join(out_dir, "index.json"), "w") as f:
    json.dump(index, f, indent=1, sort_keys=True)
print(f"{builds} built, {len(modules)} modules, {len(index['images'])} images")
