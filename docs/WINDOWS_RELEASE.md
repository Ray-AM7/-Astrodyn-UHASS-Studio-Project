# Windows release packaging

Meridian uses Qt deployment support and CPack's NSIS generator to produce one public Windows download:

- `Meridian-Windows-x64.exe`

The file is a normal Windows installer. It installs `meridian.exe` together with the Qt runtime DLLs and plugins the application requires, creates a desktop shortcut, and includes an uninstaller.

The release page will still display GitHub's automatic **Source code (zip)** and **Source code (tar.gz)** entries. Those are source archives, not the application. The only Meridian app download is `Meridian-Windows-x64.exe`.

## Local Windows build

Install:

1. Visual Studio 2022 with **Desktop development with C++**.
2. CMake.
3. Qt 6 for **MSVC 2022 64-bit**.
4. NSIS 3.03 or newer.

Open PowerShell in the repository root and run:

```powershell
./scripts/package_windows.ps1 -QtRoot "C:/Qt/6.8.3/msvc2022_64"
```

The script configures a 64-bit Release build, runs the regression tests, deploys the Qt runtime, and writes this installer to `dist/`:

```text
dist/Meridian-Windows-x64.exe
```

Packaging fails rather than silently falling back to a ZIP when NSIS is missing.

## Automated GitHub release

The repository includes `.github/workflows/windows-release.yml`. It intentionally runs on `windows-2022` to match the MSVC 2022 Qt package.

To publish a release:

```bash
git tag -a v0.1.4 -m "Meridian v0.1.4"
git push origin v0.1.4
```

The workflow:

1. installs Qt and NSIS;
2. builds Meridian with Visual Studio 2022;
3. runs the regression tests;
4. creates `Meridian-Windows-x64.exe`;
5. uploads that installer as the workflow artifact;
6. attaches the same installer to the tagged GitHub Release.

The stable direct-download URL is:

```text
https://github.com/OWNER/REPOSITORY/releases/latest/download/Meridian-Windows-x64.exe
```

Replace `OWNER/REPOSITORY` with the actual GitHub path.
