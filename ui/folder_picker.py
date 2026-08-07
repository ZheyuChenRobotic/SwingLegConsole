from __future__ import annotations

"""Large, readable folder picker adapted from host_test_backend_2."""

from pathlib import Path

from PyQt5.QtCore import QUrl
from PyQt5.QtWidgets import QFileDialog, QWidget


FOLDER_PICKER_STYLE = """
QFileDialog { background: #0B1320; color: #F5F8FC; }
QFileDialog QLabel { color: #F5F8FC; }
QFileDialog QTreeView,
QFileDialog QListView {
    background: #FFFFFF;
    color: #111827;
    alternate-background-color: #F3F6FA;
    selection-background-color: #1769AA;
    selection-color: #FFFFFF;
    border: 1px solid #52657C;
}
QFileDialog QTreeView::item,
QFileDialog QListView::item { color: #111827; padding: 3px; }
QFileDialog QTreeView::item:selected,
QFileDialog QListView::item:selected {
    background: #1769AA;
    color: #FFFFFF;
}
QFileDialog QHeaderView::section {
    background: #17263B;
    color: #FFFFFF;
    padding: 7px;
    border: 0;
    border-right: 1px solid #35557C;
}
QFileDialog QLineEdit,
QFileDialog QComboBox {
    background: #FFFFFF;
    color: #111827;
    border: 1px solid #52657C;
    padding: 6px;
}
QFileDialog QComboBox QAbstractItemView {
    background: #FFFFFF;
    color: #111827;
    selection-background-color: #1769AA;
    selection-color: #FFFFFF;
}
QFileDialog QPushButton {
    background: #18304D;
    color: #FFFFFF;
    border: 1px solid #35557C;
    border-radius: 5px;
    padding: 7px 12px;
}
QFileDialog QPushButton:hover { background: #24517D; }
"""


def choose_folder(
    parent: QWidget | None,
    title: str,
    initial_dir: str | Path | None = None,
) -> str:
    dialog = QFileDialog(parent, title)
    dialog.setFileMode(QFileDialog.Directory)
    dialog.setOption(QFileDialog.DontUseNativeDialog, True)
    dialog.setOption(QFileDialog.ShowDirsOnly, False)
    dialog.setViewMode(QFileDialog.Detail)
    dialog.setLabelText(QFileDialog.Accept, "选择文件夹")
    dialog.setLabelText(QFileDialog.Reject, "取消")
    dialog.setLabelText(QFileDialog.FileName, "文件夹:")
    dialog.resize(1050, 680)
    # The application-wide dark theme otherwise leaves pale item text on the
    # non-native dialog's white file views.  Scope a high-contrast palette to
    # the chooser so directories stay readable without changing the main UI.
    dialog.setStyleSheet(FOLDER_PICKER_STYLE)

    initial_text = str(initial_dir or "").strip()
    if initial_text and Path(initial_text).exists():
        dialog.setDirectory(initial_text)

    sidebar_urls = [
        QUrl.fromLocalFile(str(Path.home() / "Desktop")),
        QUrl.fromLocalFile(str(Path.home() / "Documents")),
        QUrl.fromLocalFile("C:/"),
    ]
    if Path("D:/").exists():
        sidebar_urls.append(QUrl.fromLocalFile("D:/"))
    dialog.setSidebarUrls(sidebar_urls)

    if dialog.exec_() != QFileDialog.Accepted:
        return ""
    selected = dialog.selectedFiles()
    return selected[0] if selected else ""
