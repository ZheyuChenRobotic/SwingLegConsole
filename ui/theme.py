APP_STYLE = r"""
* {
    font-family: "Microsoft YaHei UI", "Segoe UI";
    font-size: 15px;
    color: #DCE7F7;
}
QMainWindow, QWidget#Root {
    background: #080D18;
}
QDialog {
    background: #101827;
}
QWidget#ScrollContent {
    background: #080D18;
}
QLabel#Eyebrow {
    color: #62E5D2;
    font-size: 13px;
    font-weight: 700;
    letter-spacing: 2px;
}
QLabel#Title {
    color: #F3F7FF;
    font-size: 30px;
    font-weight: 700;
}
QLabel#Subtitle, QLabel[muted="true"] {
    color: #7F90A9;
}
QLabel#SectionTitle {
    color: #F3F7FF;
    font-size: 18px;
    font-weight: 700;
}
QLabel#CardHint {
    color: #71839E;
    font-size: 13px;
}
QFrame#Card {
    background: #101827;
    border: 1px solid #1E2A3E;
    border-radius: 14px;
}
QFrame#HeaderLine {
    background: #1A273B;
    min-height: 1px;
    max-height: 1px;
}
QFrame#StatusPill {
    background: #0E1725;
    border: 1px solid #223149;
    border-radius: 17px;
}
QLabel#StatusDot {
    background: #5E6C80;
    border-radius: 5px;
    min-width: 10px;
    max-width: 10px;
    min-height: 10px;
    max-height: 10px;
}
QLabel#StatusDot[state="ok"] { background: #2FD6A3; }
QLabel#StatusDot[state="warn"] { background: #F3B65A; }
QLabel#StatusDot[state="error"] { background: #FF6078; }
QLabel#StatusDot[state="busy"] { background: #4FA7FF; }
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
    background: #0B1220;
    border: 1px solid #26364F;
    border-radius: 8px;
    padding: 8px 10px;
    min-height: 20px;
    selection-background-color: #1FBFAE;
}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {
    border: 1px solid #2DD4BF;
    background: #0D1726;
}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {
    color: #536176;
    background: #0A101B;
}
QComboBox::drop-down { border: none; width: 26px; }
QComboBox QAbstractItemView {
    background: #111B2B;
    border: 1px solid #2A3A53;
    selection-background-color: #1B887F;
    outline: 0;
}
QPushButton, QToolButton {
    background: #17243A;
    border: 1px solid #2A3D59;
    border-radius: 8px;
    padding: 8px 14px;
    font-weight: 600;
}
QPushButton:hover, QToolButton:hover { background: #20314B; border-color: #3E587B; }
QPushButton:pressed, QToolButton:pressed { background: #0E1929; }
QPushButton:disabled, QToolButton:disabled { color: #536176; background: #101725; border-color: #1B2638; }
QPushButton[role="primary"] {
    color: #061411;
    background: #2DD4BF;
    border-color: #43E4CE;
}
QPushButton[role="primary"]:hover { background: #55E3D0; }
QPushButton[role="danger"] {
    color: #FFF4F5;
    background: #9F2943;
    border-color: #D94461;
}
QPushButton[role="danger"]:hover { background: #BF3651; }
QPushButton[role="warning"] {
    color: #211205;
    background: #F0A84A;
    border-color: #FFC06A;
}
QPushButton[role="warning"]:hover { background: #FFC06A; }
QPushButton[role="primary"]:disabled,
QPushButton[role="warning"]:disabled,
QPushButton[role="danger"]:disabled {
    color: #536176;
    background: #101725;
    border-color: #1B2638;
}
QToolButton#LegButton {
    min-width: 54px;
    min-height: 34px;
    background: #0B1220;
}
QToolButton#LegButton:checked {
    color: #051712;
    background: #36D5B6;
    border-color: #5FE5CC;
}
QToolButton#SelectionButton {
    min-height: 42px;
    background: #0B1220;
    color: #AFC0D6;
}
QToolButton#SelectionButton:checked {
    color: #071712;
    background: #63DEC9;
    border-color: #80EBD8;
}
QToolButton#HardFuseButton {
    min-width: 108px;
    min-height: 48px;
    background: #0B1220;
    color: #B9C7DA;
}
QToolButton#HardFuseButton:checked {
    color: #FFF4F5;
    background: #9F2943;
    border-color: #FF6078;
}
QLabel#SelectionSummary {
    color: #E8F4FF;
    background: #0B1220;
    border: 1px solid #2A3D59;
    border-radius: 8px;
    padding: 9px 11px;
    font-weight: 600;
}
QCheckBox { spacing: 8px; color: #A9B8CC; }
QCheckBox::indicator {
    width: 18px; height: 18px;
    border: 1px solid #39506F;
    border-radius: 5px;
    background: #0B1220;
}
QCheckBox::indicator:checked { background: #2DD4BF; border-color: #64E9D5; }
QTextEdit#LogView {
    background: #070C14;
    border: 1px solid #1D2A3D;
    border-radius: 10px;
    padding: 8px;
    color: #AFC4DE;
    font-family: "Cascadia Mono", "Consolas";
    font-size: 14px;
}
QScrollArea, QScrollArea > QWidget, QScrollArea > QWidget > QWidget {
    border: none;
    background: #080D18;
}
QScrollBar:vertical { background: transparent; width: 8px; margin: 4px 0; }
QScrollBar::handle:vertical { background: #2A3A52; min-height: 30px; border-radius: 4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QLabel#CheckBadge {
    border-radius: 8px;
    min-width: 16px; max-width: 16px;
    min-height: 16px; max-height: 16px;
    background: #26344A;
    color: #90A1B8;
    font-size: 12px;
    font-weight: 700;
}
QLabel#CheckBadge[state="ok"] { background: #167D66; color: #E8FFF9; }
QLabel#CheckBadge[state="error"] { background: #8D273D; color: #FFF0F3; }
QLabel#WarningBox {
    color: #EEC48D;
    background: #231A11;
    border: 1px solid #5E4222;
    border-radius: 9px;
    padding: 9px;
}
QToolTip {
    color: #EAF2FF;
    background: #182438;
    border: 1px solid #344A69;
    padding: 5px;
}
"""
