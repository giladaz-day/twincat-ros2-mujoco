# `TcAutoBuild` — TwinCAT 3 Automation Interface CLI

Headless C# CLI tool that uses Beckhoff's **TwinCAT Automation Interface** (`TCatSysManagerLib` + `TcXaeShell.DTE.15.0`) to:
- Open and compile a TwinCAT `.sln` without opening TwinCAT XAE UI.
- Print every Error and Warning from the Error List with file, line, and column.
- Optionally set a remote target AMS NetID, activate the configuration, and restart TwinCAT in Run Mode.

## Build the tool
```powershell
cd C:\Dev\twincat_rt\tools\TcAutoBuild
.\build_tool.ps1
```

## Usage
```powershell
# Compile only
.\TcAutoBuild.exe C:\Dev\twincat_rt\C6030_MotionRT.sln

# Clean + compile
.\TcAutoBuild.exe C:\Dev\twincat_rt\C6030_MotionRT.sln --clean

# Compile, activate on C6030-0060, and switch to Run Mode
.\TcAutoBuild.exe C:\Dev\twincat_rt\C6030_MotionRT.sln --target 5.xx.xx.xx.1.1 --activate --run
```
