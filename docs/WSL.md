# WSL Development Setup

This guide sets up LineExtraction natively in WSL (Windows Subsystem for
Linux). The steps that are the same on any Ubuntu host, and the development
container, are in [Setting up locally](development/local-setup.md); this page
adds what is particular to WSL.

## Prerequisites

1. **WSL 2** with Ubuntu 24.04. WSL 1 has limited functionality and slow file
   access.
2. **VS Code** with the WSL extension.
3. For GUI applications on Windows 10, an **X server** such as VcXsrv or
   X410. Windows 11 has WSLg built in.

Keep the checkout under `/home/...`, never under `/mnt/c/...`: file access
across the Windows boundary is 10 to 100 times slower.

## Quick Start

```bash
# The pinned toolchain, the system packages, the Python environment and
# the git hooks; finishes with tools/dev/doctor.sh.
bash tools/dev/bootstrap.sh

# Detect Qt5, OpenGL and CUDA, so Bazel builds the GUI targets.
./tools/scripts/detect_bazel_features.sh

# Build and test.
bazel build //...
bazel test //...

# The full gate, as CI runs it.
python3 -m tools.ci.targets run check
```

`bootstrap.sh` installs the pinned tools into `~/.local/bin`; add it to your
shell profile's `PATH` if a new terminal does not find them. Source
`tools/dev/shell-profile.sh` from your `~/.bashrc` for the git-aware prompt
and the project's virtualenv on `PATH`.

Open the project from WSL with `code .`. VS Code uses the `.venv`
interpreter, clangd for C++ and the repository's formatters and linters.

See [`BAZEL.md`](BAZEL.md) for the build itself.

## Running GUI Applications

### Windows 11+ (WSLg)

Windows 11 includes WSLg (WSL GUI support) - no additional setup needed!
WSLg sets `DISPLAY=:0` itself.

Just run your application:

```bash
bazel run //apps/line_analyzer:app_line_analyzer
```

### Windows 10 (X Server Required)

For Windows 10, you need an X server:

1. **Install VcXsrv** or X410
2. **Start XLaunch** with "Disable access control" checked
3. **Set `DISPLAY`** to the Windows host in your `~/.bashrc`:
   `export DISPLAY="$(ip route show default | awk '{print $3}'):0"`

Then run your application:

```bash
bazel run //apps/line_analyzer:app_line_analyzer
```

## Git Credential Setup

### Problem

When using WSL, `git push` may hang without asking for credentials because:

1. Git tries to use the Windows Git Credential Manager
2. The credential manager runs in the background and waits for GUI input
3. You don't see the authentication window

### Recommended Solution: SSH Keys

The most secure and reliable option:

1. **Generate SSH key in WSL:**

   ```bash
   ssh-keygen -t ed25519 -C "your_email@example.com"
   ```

2. **Add SSH key to GitHub:**

   ```bash
   cat ~/.ssh/id_ed25519.pub
   # Copy the output and add it to GitHub Settings → SSH Keys
   ```

3. **Change remote URL to SSH:**

   ```bash
   git remote set-url origin git@github.com:waterben/LineExtraction.git
   ```

4. **Test connection:**

   ```bash
   ssh -T git@github.com
   ```

5. **Now push works:**

   ```bash
   git push
   ```

### Alternative: Windows Git Credential Manager

Use the same credentials as Windows Git:

```bash
git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/bin/git-credential-manager.exe"
```

On first push, a Windows authentication window will appear.

### Alternative: Git Credential Manager Core

If you have Git Credential Manager Core:

```bash
git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/libexec/git-core/git-credential-manager.exe"
```

### Alternative: Store Credentials in WSL

Store credentials directly in WSL (less secure):

```bash
# Store credentials in plain text (use with caution)
git config --global credential.helper store

# Or use cache (credentials expire after timeout)
git config --global credential.helper cache
git config --global credential.cache.timeout 3600  # 1 hour
```

### Auto-Start SSH Agent

Add to your `~/.bashrc` (or the setup script does this automatically):

```bash
# Auto-start SSH agent
if [ -z "$SSH_AUTH_SOCK" ]; then
    eval "$(ssh-agent -s)" >/dev/null 2>&1
    ssh-add ~/.ssh/id_ed25519 2>/dev/null
fi
```

## Troubleshooting

`bash tools/dev/doctor.sh` lists every pinned tool and system package and whether what is
installed matches.

### Git push hangs

See [Git Credential Setup](#git-credential-setup) above. Recommended: use SSH keys.

If still hangs:

1. Kill the process: `Ctrl+C`
2. Check running processes:

   ```bash
   ps aux | grep git
   ```

3. Kill hung processes:

   ```bash
   pkill -f git-credential
   ```

4. Try with verbose output:

   ```bash
   GIT_TRACE=1 GIT_CURL_VERBOSE=1 git push
   ```

### GUI applications don't work

**Windows 11 (WSLg):**

- Should work out of the box
- Check `echo $DISPLAY` shows `:0`
- Try: `xcalc` (simple test app)

**Windows 10 (X Server):**

- Ensure X server is running (VcXsrv/X410)
- Check `echo $DISPLAY` shows correct value
- Test X server: `xcalc`
- If `xcalc` works but app doesn't, it's an OpenGL issue

### Permission denied (SSH)

If using SSH and getting permission denied:

```bash
# Check SSH agent is running
eval "$(ssh-agent -s)"

# Add your key
ssh-add ~/.ssh/id_ed25519

# Verify key is loaded
ssh-add -l

# Test GitHub connection
ssh -T git@github.com
```

## Further Reading

- [Setting up locally](development/local-setup.md)
- [VS Code WSL Documentation](https://code.visualstudio.com/docs/remote/wsl)
- [WSL 2 Best Practices](https://learn.microsoft.com/en-us/windows/wsl/setup/environment)
- [WSLg GUI Apps](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps)
- [Bazel Documentation](BAZEL.md)
