# Sourced by the driver launchers before they start gnome-terminal.
#
# When a script is run from VS Code installed as a snap, the snap's GTK/GIO/locale
# variables leak into gnome-terminal, which then loads /snap/core20 libraries and
# dies with "symbol lookup error ... __libc_pthread_init". Clearing them makes the
# launchers work from both the VS Code terminal and a normal terminal.
if [ -n "$SNAP" ]; then
  unset GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR \
        GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR GSETTINGS_SCHEMA_DIR LOCPATH
  if [ -n "$XDG_DATA_DIRS_VSCODE_SNAP_ORIG" ]; then
    export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
  fi
  if [ -n "$XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG" ]; then
    export XDG_CONFIG_DIRS="$XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG"
  fi
  unset GIO_LAUNCHED_DESKTOP_FILE SNAP SNAP_NAME SNAP_INSTANCE_NAME SNAP_REVISION
fi
