// file_dialog.h
#ifndef FILE_DIALOG_H
#define FILE_DIALOG_H

#include <filesystem>
#include <optional>
#include <string>
#ifndef _WIN32
#include <sys/types.h>
#endif

struct SDL_Window;

// The system's own "open file" window, for choosing a ROM. Windows has one
// built in; on Linux it is the zenity or kdialog program.
class FileDialog {
public:
    ~FileDialog();
    // Shows it, starting at the current ROM, if any. Returns why it could not, or "".
    std::string open(SDL_Window* parent, const std::filesystem::path& current);
    // The chosen file, once. Call every frame.
    std::optional<std::filesystem::path> poll();
    bool isOpen() const;

private:
#ifdef _WIN32
    std::optional<std::filesystem::path> chosen;
#else
    pid_t child = 0;
    int output = -1;    // pipe from the child
    std::string result;
#endif
};

#endif // FILE_DIALOG_H
