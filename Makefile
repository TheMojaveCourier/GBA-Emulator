CXX = g++
SDL2_CONFIG ?= sdl2-config
IMGUI = third_party/imgui

# Dear ImGui (the menus) is a git submodule; fetch it if the clone left it out
ifeq ($(wildcard $(IMGUI)/imgui.cpp),)
$(shell git submodule update --init $(IMGUI) 1>&2)
endif

# Add SDL2 flags. -MMD notes the headers each file uses, so changing one rebuilds it
CXXFLAGS = -std=c++17 -Wall -g -O2 `$(SDL2_CONFIG) --cflags` -Iinclude -I$(IMGUI) -I$(IMGUI)/backends -MMD -MP
# Add SDL2 linker flags
LDFLAGS = `$(SDL2_CONFIG) --libs`

SRCDIR = src
OBJDIR = obj

# List sources in compilation order to ensure core dependencies are built first
SOURCES = \
    $(SRCDIR)/memory.cpp \
    $(SRCDIR)/apu.cpp \
    $(SRCDIR)/save.cpp \
    $(SRCDIR)/debug.cpp \
    $(SRCDIR)/cpu_debug.cpp \
    $(SRCDIR)/cpu.cpp \
    $(SRCDIR)/bios.cpp \
    $(SRCDIR)/ppu.cpp \
    $(SRCDIR)/display.cpp \
    $(SRCDIR)/file_dialog.cpp \
    $(SRCDIR)/audio.cpp \
    $(SRCDIR)/main.cpp

IMGUI_SOURCES = imgui imgui_draw imgui_tables imgui_widgets imgui_impl_sdl2 imgui_impl_sdlrenderer2

OBJECTS = $(SOURCES:$(SRCDIR)/%.cpp=$(OBJDIR)/%.o) $(IMGUI_SOURCES:%=$(OBJDIR)/imgui/%.o)

EXECUTABLE = gba_emulator

ifeq ($(OS),Windows_NT)
EXECUTABLE = gba_emulator.exe
WINDRES ?= windres
OBJECTS += $(OBJDIR)/resource.o  # the icon
# Everything linked in: the .exe runs on a double click without DLLs beside it
LDFLAGS = -static `$(SDL2_CONFIG) --static-libs` -lcomdlg32
endif

all: $(EXECUTABLE)

$(EXECUTABLE): $(OBJECTS)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

$(OBJDIR)/%.o: $(SRCDIR)/%.cpp Makefile
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJDIR)/imgui/%.o: $(IMGUI)/%.cpp Makefile
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJDIR)/imgui/%.o: $(IMGUI)/backends/%.cpp Makefile
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJDIR)/resource.o: packaging/windows/resource.rc assets/icon.ico Makefile
	@mkdir -p $(@D)
	$(WINDRES) --include-dir=assets $< -o $@

# Linux: adds the emulator to the applications menu and its icon to the desktop
PREFIX ?= $(HOME)/.local
BIN = $(PREFIX)/bin/$(EXECUTABLE)
ICON = $(PREFIX)/share/icons/hicolor/256x256/apps/gba-emulator.png
LAUNCHER = $(PREFIX)/share/applications/gba-emulator.desktop
DESKTOP_DIR = $$(xdg-user-dir DESKTOP 2>/dev/null)

install: $(EXECUTABLE)
	install -Dm755 $(EXECUTABLE) "$(BIN)"
	install -Dm644 assets/icon.png "$(ICON)"
	mkdir -p "$(dir $(LAUNCHER))"
	sed -e 's|@BIN@|$(BIN)|' -e 's|@ICON@|$(ICON)|' packaging/gba-emulator.desktop > "$(LAUNCHER)"
	dir="$(DESKTOP_DIR)"; \
	if [ -d "$$dir" ] && [ "$$dir" != "$(HOME)" ]; then \
		install -m755 "$(LAUNCHER)" "$$dir/"; \
		gio set "$$dir/gba-emulator.desktop" metadata::trusted true 2>/dev/null || true; \
	fi

uninstall:
	rm -f "$(BIN)" "$(ICON)" "$(LAUNCHER)"
	dir="$(DESKTOP_DIR)"; [ -z "$$dir" ] || rm -f "$$dir/gba-emulator.desktop"

clean:
	rm -rf $(OBJDIR) $(EXECUTABLE)

-include $(OBJECTS:.o=.d)

.PHONY: all clean install uninstall
