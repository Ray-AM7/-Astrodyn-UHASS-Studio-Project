# Windows release packaging

Meridian uses Qt's deployment support and CPack to generate two Windows downloads:

- `Meridian-Windows-x64.zip`: portable package; extract it and run `meridian.exe`.
- `Meridian-Windows-x64.exe`: one-file installer; install Meridian and launch it from the Start menu or desktop shortcut.

The installed application still contains Qt runtime DLLs beside `meridian.exe`. This is the normal Qt deployment model. Producing one self-contained runtime executable would require a separate static Qt build and is not the recommended release path for this project.

## Local Windows build

Install:

1. Visual Studio 2022 with **Desktop development with C++**.
2. CMake.
3. Qt 6 for **MSVC 2022 64-bit**.
4. NSIS, only if you want the installer EXE.

Open PowerShell in the repository root and run:

```powershell
./scripts/package_windows.ps1 -QtRoot "C:/Qt/6.8.3/msvc2022_64"
```

The script configures a 64-bit Release build, runs the regression tests, deploys the Qt runtime, and writes the release files to `dist/`.

To create only the portable ZIP when NSIS is unavailable, run the same command. The script automatically skips the installer.

## Automated GitHub release

The repository includes `.github/workflows/windows-release.yml`.

To test it without publishing a release:

1. Open the repository's **Actions** page.
2. Select **Windows Release**.
3. Choose **Run workflow**.
4. Download the generated artifact after the workflow finishes.

To publish a public release:

```bash
git tag -a v0.1.0 -m "Meridian v0.1.0"
git push origin v0.1.0
```

The workflow builds and tests Meridian on Windows, creates the portable ZIP and installer EXE, and attaches both files to a GitHub Release.
