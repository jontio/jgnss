# Run by cmake --install (gui/CMakeLists.txt's install(SCRIPT)): writes
# jgnss's menu entry and installs it into DATADIR/applications. It's
# written then, not when CMake configures, so Exec and Icon say where jgnss
# and its icon went (cmake --install --prefix can change that). DESTDIR, a
# folder the files are staged in for a package, isn't in them: file(INSTALL)
# puts it in front of where the file goes.
#   GNSS_GUI_BINDIR, GNSS_GUI_DATADIR   GNUInstallDirs' (under the prefix, or absolute)
#   GNSS_GUI_DESKTOP                    where it's written first (the build folder)
foreach(d BINDIR DATADIR)
    if(IS_ABSOLUTE "${GNSS_GUI_${d}}")
        set(${d} "${GNSS_GUI_${d}}")
    else()
        set(${d} "${CMAKE_INSTALL_PREFIX}/${GNSS_GUI_${d}}")
    endif()
endforeach()
set(icon "${DATADIR}/icons/hicolor/48x48/apps/jgnss.png")
# (Exec's program quoted, as the Desktop Entry spec says: \ " ` $ escaped
# with a backslash and % doubled; then, for both keys, each backslash doubled
# again, the file's own escape)
set(exec "${BINDIR}/jgnss")
string(REPLACE "\\" "\\\\" exec "${exec}")
string(REPLACE "\"" "\\\"" exec "${exec}")
string(REPLACE "`" "\\`" exec "${exec}")
string(REPLACE "\$" "\\\$" exec "${exec}")
string(REPLACE "%" "%%" exec "${exec}")
string(REPLACE "\\" "\\\\" exec "${exec}")
string(REPLACE "\\" "\\\\" icon "${icon}")
# (one main category, Science: two, as Science;Utility; was, can put it in a
# menu twice, desktop-file-validate says)
file(WRITE "${GNSS_GUI_DESKTOP}" "[Desktop Entry]
Type=Application
Name=JGNSS
GenericName=GNSS receiver
Comment=GPS, Galileo, BeiDou and QZSS receiver for an SDR, with RTK
Keywords=GPS;GNSS;RTK;SDR;Galileo;BeiDou;QZSS;
Exec=\"${exec}\"
Icon=${icon}
Terminal=false
Categories=Science;Geoscience;
")
file(INSTALL DESTINATION "${DATADIR}/applications" TYPE FILE FILES "${GNSS_GUI_DESKTOP}")
