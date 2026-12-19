// Cli.cs - the command line of UnhobbleX.exe. It sets up or removes every supported game without the panel window.
// The setup program (installer\UnhobbleX-Setup.nsi) runs it. It calls the same Installer code as the Games page, one game after another.
//   UnhobbleX.exe --list          shows each supported game and its state
//   UnhobbleX.exe --setup-all     sets up every supported game that it finds, and turns its PhysX effects on where they are off
//   UnhobbleX.exe --remove-all    puts the original files back in every game that is set up
// Exit code: 0 done or nothing to do, 1 a game failed, 2 the command could not start.
// This file keeps to C# 5, so that the older csc.exe that comes with Windows can build it.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;

namespace UnhobbleX
{
    static class Cli
    {
        public const int Done = 0, GameFailed = 1, CannotStart = 2;
        const string ListOption = "--list", SetUpOption = "--setup-all", RemoveOption = "--remove-all", HelpOption = "--help";
        const int MaxLogBytes = 256 * 1024;

        static StreamWriter log;
        static string logPath;

        // The exe has no console of its own. This lets it print in the console of the program that started it.
        [DllImport("kernel32.dll")] static extern bool AttachConsole(int processId);

        // The option that an argument stands for, or null when the argument is not a command line option.
        static string Option(string argument)
        {
            if (argument == null) return null;
            string a = argument.ToLowerInvariant();
            if (a == ListOption || a == SetUpOption || a == RemoveOption || a == HelpOption) return a;
            return a == "-h" || a == "/?" ? HelpOption : null;
        }

        // True when the arguments ask for a command. Every other argument list starts the panel window.
        public static bool Wants(string[] args)
        {
            foreach (string a in args) if (Option(a) != null) return true;
            return false;
        }

        public static int Run(string[] args)
        {
            AttachParentConsole();
            string command = null, rejected = null;
            foreach (string a in args)
            {
                string option = Option(a);
                if (option == null || (command != null && command != option)) { if (rejected == null) rejected = a; }
                else command = option;
            }
            if (rejected != null) { Say("Option not accepted: " + rejected); Say(""); ShowHelp(); return CannotStart; }
            if (command == null) { ShowHelp(); return CannotStart; }
            if (command == HelpOption) { ShowHelp(); return Done; }
            PrepareDataFolder();
            OpenLog(command);
            try
            {
                if (command == SetUpOption && Installer.OurLoader() == null)
                {
                    Say("UnhobbleX cannot find its loader file. Install UnhobbleX again. Keep the " + AppFiles.Name + " folder next to UnhobbleX.exe.");
                    return CannotStart;
                }
                List<GameInfo> games = Installer.FindGames();
                if (command == SetUpOption) return SetUpAll(games);
                if (command == RemoveOption) return RemoveAll(games);
                ListGames(games);
                return Done;
            }
            catch (Exception ex) { Say("The command stopped. " + Reason(ex)); return CannotStart; }
            finally
            {
                if (logPath != null && command != ListOption) Say("Log file: " + logPath);
                SceneLauncher.RemoveAdminCopy();
                CloseLog();
            }
        }

        static void AttachParentConsole()
        {
            if (Environment.OSVersion.Platform != PlatformID.Win32NT) return;
            try { AttachConsole(-1); } catch (Exception) { }
        }

        static void ShowHelp()
        {
            Say("UnhobbleX command line");
            Say("");
            Say("  UnhobbleX.exe --list         Show each supported game and its state.");
            Say("  UnhobbleX.exe --setup-all    Set up UnhobbleX in every supported game that it finds.");
            Say("  UnhobbleX.exe --remove-all   Put the original files back in every game.");
            Say("  UnhobbleX.exe --help         Show this text.");
            Say("");
            Say("Close the games before you start.");
            Say("Run the command as administrator if a game folder needs it.");
            Say("In a command prompt, start the program with start /wait to wait for the result.");
            Say("Exit code 0 means done. Exit code 1 means a game failed. Exit code 2 means the command did not start.");
        }

        // The panel asks before it keeps its data in a temporary folder. A command has nobody to ask, so it does this by itself.
        // The data folder must be chosen before DataFolder.Root is read for the first time.
        static void PrepareDataFolder()
        {
            if (string.IsNullOrEmpty(Environment.GetEnvironmentVariable(DataFolder.Variable)) && !DataFolder.CanWrite(Path.Combine(DataFolder.ExeFolder, DataFolder.Name)))
                Environment.SetEnvironmentVariable(DataFolder.Variable, Path.Combine(Path.GetTempPath(), DataFolder.Name));
            Environment.SetEnvironmentVariable(DataFolder.Variable, DataFolder.Root);
        }

        // The log goes in the data folder, or in the temp folder when the data folder cannot be written. It starts again when it is larger than 256 KB.
        // It is not in %ProgramData%\UnhobbleX: the panel only accepts that folder when it is private to administrators (see SceneLauncher).
        static void OpenLog(string command)
        {
            string[] places = { Path.Combine(DataFolder.Root, "setup.log"), Path.Combine(Path.GetTempPath(), "UnhobbleX-setup.log") };
            foreach (string path in places)
            {
                try
                {
                    Directory.CreateDirectory(Path.GetDirectoryName(path));
                    if (File.Exists(path) && new FileInfo(path).Length > MaxLogBytes) File.Delete(path);
                    log = new StreamWriter(path, true, new UTF8Encoding(false));
                    log.AutoFlush = true;
                    logPath = path;
                    log.WriteLine("---- " + DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture) + " " + command);
                    return;
                }
                catch (Exception) { log = null; logPath = null; }
            }
        }

        static void CloseLog()
        {
            try { if (log != null) log.Dispose(); } catch (Exception) { }
            log = null;
        }

        static void Say(string line)
        {
            try { Console.Out.WriteLine(line); } catch (Exception) { }
            try { if (log != null) log.WriteLine(line); } catch (Exception) { }
        }

        static string Reason(Exception ex)
        {
            string text = ex.Message.Replace("\r", " ").Replace("\n", " ").Trim();
            if (ex is UnauthorizedAccessException && text.IndexOf("administrator", StringComparison.OrdinalIgnoreCase) < 0) text += " Run this command as administrator.";
            return text;
        }

        static string StateWord(GameInfo g)
        {
            if (g.Running) return "running";
            if (!g.CoreOk) return "unsupported build";
            if (g.State == LoaderState.Original) return "not set up";
            if (g.SetupIncomplete) return "setup incomplete";
            if (g.State == LoaderState.Outdated) return "update needed";
            return GamesView.Fixable(g) ? "set up, game effects off" : "set up";
        }

        static void ListGames(List<GameInfo> games)
        {
            foreach (GameInfo g in games)
            {
                string name = GamesView.DisplayName(g.Def);
                if (g.Dir == null) { Say(name + ": not found."); continue; }
                Say(name + ": " + StateWord(g) + ".");
                Say("  Folder: " + g.Dir);
                if (!g.CoreOk) Say("  Reason: " + GamesView.FirstSentence(g.CoreText ?? ""));
            }
        }

        // It does the same steps as "Set up all" on the Games page. It sets up or updates the loader,
        // then it turns PhysX effects on where they are off.
        // A game that is running or has an unsupported PhysX build is not changed. One failed game does not stop the others.
        static int SetUpAll(List<GameInfo> games)
        {
            int found = 0, setUp = 0, already = 0, skipped = 0, failed = 0;
            foreach (GameInfo g in games)
            {
                if (g.Dir == null) continue;
                found++;
                string name = GamesView.DisplayName(g.Def);
                if (g.Running) { Say(name + ": failed. The game is running. Close the game first."); failed++; continue; }
                if (!g.CoreOk) { Say(name + ": skipped. " + GamesView.FirstSentence(g.CoreText ?? "")); skipped++; continue; }
                bool install = g.State != LoaderState.Current, effects = GamesView.Fixable(g);
                if (!install && !effects) { Say(name + ": already set up."); already++; continue; }
                try
                {
                    if (install) GamesView.InstallOne(g);
                    if (effects) Installer.TurnOnPhysXEffects(g);
                    Say(name + ": set up.");
                    setUp++;
                }
                catch (Exception ex) { Say(name + ": failed. " + Reason(ex)); failed++; }
            }
            if (found == 0) Say("No supported game was found. Open the UnhobbleX panel and use Browse for Game Folder to add one.");
            else Say("Result: " + setUp + " set up, " + already + " already set up, " + skipped + " skipped, " + failed + " failed.");
            if (failed > 0) Say("Fix the reasons above, then run this command again.");
            return failed > 0 ? GameFailed : Done;
        }

        // The same steps as "Remove all" on the Games page. A game with no kept copy of its original loader stays as it is:
        // removing it anyway leaves the game without a PhysXLoader.dll, and only the person who owns the game can decide that.
        static int RemoveAll(List<GameInfo> games)
        {
            int removed = 0, notSetUp = 0, failed = 0;
            foreach (GameInfo g in games)
            {
                if (g.Dir == null) continue;
                string name = GamesView.DisplayName(g.Def);
                if (g.State == LoaderState.Original) { Say(name + ": not set up."); notSetUp++; continue; }
                if (g.Running) { Say(name + ": failed. The game is running. Close the game first."); failed++; continue; }
                try
                {
                    GamesView.RemoveOne(g);
                    Say(name + ": removed. The original files are back.");
                    removed++;
                }
                catch (NoBackupException)
                {
                    Say(name + ": failed. No copy of the original PhysXLoader.dll is kept, so UnhobbleX is still in this game. Remove it in the UnhobbleX panel, or let Steam verify the game files.");
                    failed++;
                }
                catch (Exception ex) { Say(name + ": failed. " + Reason(ex)); failed++; }
            }
            Say("Result: " + removed + " removed, " + notSetUp + " not set up, " + failed + " failed.");
            if (failed > 0) Say("Fix the reasons above, then run this command again.");
            return failed > 0 ? GameFailed : Done;
        }
    }
}
