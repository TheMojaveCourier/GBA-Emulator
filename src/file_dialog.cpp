#include "file_dialog.h"

#ifdef _WIN32

#include <SDL2/SDL.h>
#include <SDL2/SDL_syswm.h>
#include <commdlg.h>
#include <utility>
#include <vector>

// GetOpenFileNameW only returns when the window is closed
std::string FileDialog::open(SDL_Window* parent, const std::filesystem::path& current) {
    const std::filesystem::path folder = current.parent_path();
    std::vector<wchar_t> file(32768, L'\0');
    OPENFILENAMEW dialog = {};
    dialog.lStructSize = sizeof(dialog);
    SDL_SysWMinfo info;
    SDL_VERSION(&info.version);
    if (SDL_GetWindowWMInfo(parent, &info)) dialog.hwndOwner = info.info.win.window;
    dialog.lpstrTitle = L"Load ROM";
    dialog.lpstrFilter = L"GBA ROMs (*.gba;*.agb)\0*.gba;*.agb\0All files (*.*)\0*.*\0";
    dialog.lpstrFile = file.data();
    dialog.nMaxFile = static_cast<DWORD>(file.size());
    dialog.lpstrInitialDir = folder.empty() ? nullptr : folder.c_str();
    // NOCHANGEDIR: relative paths given on the command line stay valid
    dialog.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR | OFN_HIDEREADONLY;

    if (GetOpenFileNameW(&dialog)) chosen = file.data();
    else if (CommDlgExtendedError()) return "Cannot open the file window";
    return "";
}

std::optional<std::filesystem::path> FileDialog::poll() {
    return std::exchange(chosen, std::nullopt);
}

bool FileDialog::isOpen() const { return false; }

FileDialog::~FileDialog() = default;

#else

#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

// Starts a program without a shell, its standard output going to a pipe.
// Returns its process id, or 0 if it could not be started.
pid_t start(const std::vector<std::string>& arguments, int& output) {
    int ends[2];
    if (pipe2(ends, O_CLOEXEC) != 0) return 0;
    fcntl(ends[0], F_SETFL, O_NONBLOCK);

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
    std::vector<char*> argv;
    for (const std::string& argument : arguments) argv.push_back(const_cast<char*>(argument.c_str()));
    argv.push_back(nullptr);

    pid_t child = 0;
    if (posix_spawnp(&child, argv[0], &actions, nullptr, argv.data(), environ) != 0) child = 0;
    posix_spawn_file_actions_destroy(&actions);

    close(ends[1]);
    if (child) output = ends[0];
    else close(ends[0]);
    return child;
}

}  // namespace

std::string FileDialog::open(SDL_Window*, const std::filesystem::path& current) {
    // With no locale set, zenity prints non-ASCII file names as '?'
    if (!std::getenv("LANG") && !std::getenv("LC_ALL")) setenv("LC_CTYPE", "C.UTF-8", 0);
    std::vector<std::string> zenity = {"zenity", "--file-selection", "--title=Load ROM",
                                       "--file-filter=GBA ROMs | *.gba *.agb *.GBA *.AGB",
                                       "--file-filter=All files | *"};
    // The file, not its folder: zenity 4 would select a folder in its parent, not open it
    if (!current.empty()) zenity.push_back("--filename=" + current.string());
    const std::vector<std::string> kdialog = {"kdialog", "--title", "Load ROM", "--getopenfilename",
                                              current.empty() ? "." : current.string(),
                                              "GBA ROMs (*.gba *.agb *.GBA *.AGB)|All files (*)"};

    const char* desktop = std::getenv("XDG_CURRENT_DESKTOP");
    const bool kde = desktop && std::strstr(desktop, "KDE");
    for (const auto& command : {kde ? kdialog : zenity, kde ? zenity : kdialog}) {
        child = start(command, output);
        if (child) return "";
    }
    return "Install zenity or kdialog to choose a ROM, or pass its path on the command line.";
}

std::optional<std::filesystem::path> FileDialog::poll() {
    if (!child) return std::nullopt;

    int status = 0;
    const pid_t finished = waitpid(child, &status, WNOHANG);
    char buffer[4096];
    ssize_t count;
    while ((count = read(output, buffer, sizeof(buffer))) > 0) result.append(buffer, count);
    if (finished == 0) return std::nullopt;  // still open

    close(output);
    child = 0;
    std::string chosen = std::exchange(result, {});
    if (!chosen.empty() && chosen.back() == '\n') chosen.pop_back();
    const bool cancelled = finished > 0 && !(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    if (cancelled || chosen.empty()) return std::nullopt;
    return std::filesystem::u8path(chosen);
}

bool FileDialog::isOpen() const { return child != 0; }

FileDialog::~FileDialog() {
    if (!child) return;
    kill(child, SIGTERM);
    waitpid(child, nullptr, 0);
    close(output);
}

#endif
