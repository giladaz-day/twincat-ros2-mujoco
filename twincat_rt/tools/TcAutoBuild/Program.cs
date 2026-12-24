using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using EnvDTE;
using EnvDTE80;
using TCatSysManagerLib;

namespace TcAutoBuild
{
    /// <summary>
    /// Headless TwinCAT 3 Automation Interface CLI tool.
    /// Compiles a TwinCAT solution, prints ErrorList errors/warnings, and optionally
    /// sets the target AMS NetID, activates the configuration, and restarts TwinCAT.
    /// </summary>
    internal static class Program
    {
        private const string DefaultDteProgId = "TcXaeShell.DTE.15.0";

        [STAThread]
        private static int Main(string[] args)
        {
            if (args.Length == 0 || HasFlag(args, "-h") || HasFlag(args, "--help"))
            {
                PrintUsage();
                return 1;
            }

            string slnPath = Path.GetFullPath(args[0]);
            if (!File.Exists(slnPath))
            {
                Console.Error.WriteLine("[ERROR] Solution file not found: " + slnPath);
                return 2;
            }

            string progId = GetOption(args, "--progid") ?? DefaultDteProgId;
            string targetNetId = GetOption(args, "--target");
            bool doActivate = HasFlag(args, "--activate");
            bool doRun = HasFlag(args, "--run");
            bool doClean = HasFlag(args, "--clean");

            DTE2 dte = null;
            MessageFilter.Register();

            try
            {
                Console.WriteLine("[INFO] Starting TwinCAT Automation Interface (" + progId + ")...");
                Type dteType = Type.GetTypeFromProgID(progId, true);
                dte = (DTE2)Activator.CreateInstance(dteType, true);
                dte.SuppressUI = true;
                dte.MainWindow.Visible = false;
                dte.UserControl = false;

                Console.WriteLine("[INFO] Opening solution: " + slnPath);
                dte.Solution.Open(slnPath);

                // Find the TwinCAT project item inside the solution (.tsproj)
                ITcSysManager3 sysManager = FindSysManager(dte.Solution);
                if (!string.IsNullOrEmpty(targetNetId))
                {
                    if (sysManager == null)
                    {
                        Console.Error.WriteLine("[ERROR] Could not locate TwinCAT system manager in solution.");
                        return 3;
                    }
                    Console.WriteLine("[INFO] Setting target AMS NetID: " + targetNetId);
                    sysManager.SetTargetNetId(targetNetId);
                }

                SolutionBuild2 sb = (SolutionBuild2)dte.Solution.SolutionBuild;
                if (doClean)
                {
                    Console.WriteLine("[INFO] Cleaning solution...");
                    sb.Clean(true);
                }

                Console.WriteLine("[INFO] Building solution...");
                sb.Build(true);

                int errorCount = 0;
                int warningCount = 0;
                ErrorItems items = dte.ToolWindows.ErrorList.ErrorItems;
                Console.WriteLine("[INFO] ErrorList entries: " + items.Count);

                for (int i = 1; i <= items.Count; i++)
                {
                    ErrorItem item = items.Item(i);
                    string level;
                    if (item.ErrorLevel == vsBuildErrorLevel.vsBuildErrorLevelHigh)
                    {
                        level = "ERROR";
                        errorCount++;
                    }
                    else if (item.ErrorLevel == vsBuildErrorLevel.vsBuildErrorLevelMedium)
                    {
                        level = "WARN ";
                        warningCount++;
                    }
                    else
                    {
                        level = "INFO ";
                    }

                    string file = string.IsNullOrEmpty(item.FileName) ? "<project>" : item.FileName;
                    Console.WriteLine(string.Format("[{0}] {1}({2},{3}): {4}",
                        level, file, item.Line, item.Column, item.Description));
                }

                int failedProjects = sb.LastBuildInfo;
                Console.WriteLine(string.Format(
                    "[SUMMARY] FailedProjects={0} Errors={1} Warnings={2}",
                    failedProjects, errorCount, warningCount));

                if (failedProjects != 0 || errorCount > 0)
                {
                    return 1;
                }

                if (doActivate)
                {
                    if (sysManager == null)
                    {
                        Console.Error.WriteLine("[ERROR] Cannot activate: TwinCAT system manager not found.");
                        return 3;
                    }
                    Console.WriteLine("[INFO] Activating configuration on target...");
                    sysManager.ActivateConfiguration();
                    Console.WriteLine("[INFO] Configuration activated.");
                }

                if (doRun)
                {
                    if (sysManager == null)
                    {
                        Console.Error.WriteLine("[ERROR] Cannot restart TwinCAT: system manager not found.");
                        return 3;
                    }
                    Console.WriteLine("[INFO] Starting/restarting TwinCAT in Run Mode...");
                    sysManager.StartRestartTwinCAT();
                    Console.WriteLine("[INFO] TwinCAT restart triggered.");
                }

                return 0;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine("[EXCEPTION] " + ex.GetType().Name + ": " + ex.Message);
                Console.Error.WriteLine(ex.StackTrace);
                return 99;
            }
            finally
            {
                if (dte != null)
                {
                    try { dte.Solution.Close(false); } catch { }
                    try { dte.Quit(); } catch { }
                    try { Marshal.ReleaseComObject(dte); } catch { }
                }
                MessageFilter.Revoke();
            }
        }

        private static ITcSysManager3 FindSysManager(Solution solution)
        {
            foreach (Project proj in solution.Projects)
            {
                try
                {
                    ITcSysManager3 sm = proj.Object as ITcSysManager3;
                    if (sm != null)
                    {
                        return sm;
                    }
                }
                catch
                {
                    // Skip non-TwinCAT projects
                }
            }
            return null;
        }

        private static bool HasFlag(string[] args, string flag)
        {
            foreach (string a in args)
            {
                if (string.Equals(a, flag, StringComparison.OrdinalIgnoreCase))
                {
                    return true;
                }
            }
            return false;
        }

        private static string GetOption(string[] args, string name)
        {
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (string.Equals(args[i], name, StringComparison.OrdinalIgnoreCase))
                {
                    return args[i + 1];
                }
            }
            return null;
        }

        private static void PrintUsage()
        {
            Console.WriteLine("Usage: TcAutoBuild.exe <path-to-solution.sln> [options]");
            Console.WriteLine("  --progid <id>      DTE ProgID (default: TcXaeShell.DTE.15.0)");
            Console.WriteLine("  --clean            Clean solution before building");
            Console.WriteLine("  --target <netId>   Set target AMS NetID (e.g. 5.xx.xx.xx.1.1)");
            Console.WriteLine("  --activate         Activate TwinCAT configuration after successful build");
            Console.WriteLine("  --run              Start/restart TwinCAT in Run Mode after activation");
        }
    }

    /// <summary>
    /// Standard COM IOleMessageFilter implementation required for reliable DTE automation calls.
    /// </summary>
    [ComImport, Guid("00000016-0000-0000-C000-000000000046"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    internal interface IOleMessageFilter
    {
        [PreserveSig]
        int HandleInComingCall(int dwCallType, IntPtr hTaskCaller, int dwTickCount, IntPtr lpInterfaceInfo);

        [PreserveSig]
        int RetryRejectedCall(IntPtr hTaskCallee, int dwTickCount, int dwRejectType);

        [PreserveSig]
        int MessagePending(IntPtr hTaskCallee, int dwTickCount, int dwPendingType);
    }

    internal class MessageFilter : IOleMessageFilter
    {
        [DllImport("Ole32.dll")]
        private static extern int CoRegisterMessageFilter(IOleMessageFilter newFilter, out IOleMessageFilter oldFilter);

        public static void Register()
        {
            IOleMessageFilter oldFilter;
            CoRegisterMessageFilter(new MessageFilter(), out oldFilter);
        }

        public static void Revoke()
        {
            IOleMessageFilter oldFilter;
            CoRegisterMessageFilter(null, out oldFilter);
        }

        int IOleMessageFilter.HandleInComingCall(int dwCallType, IntPtr hTaskCaller, int dwTickCount, IntPtr lpInterfaceInfo)
        {
            return 0; // SERVERCALL_ISHANDLED
        }

        int IOleMessageFilter.RetryRejectedCall(IntPtr hTaskCallee, int dwTickCount, int dwRejectType)
        {
            if (dwRejectType == 2) // SERVERCALL_RETRYLATER
            {
                System.Threading.Thread.Sleep(50);
                return 99; // Retry immediately
            }
            return -1; // Cancel
        }

        int IOleMessageFilter.MessagePending(IntPtr hTaskCallee, int dwTickCount, int dwPendingType)
        {
            return 2; // PENDINGMSG_WAITDEFPROCESS
        }
    }
}
