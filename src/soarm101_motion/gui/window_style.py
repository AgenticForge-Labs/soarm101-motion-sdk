"""Styling helpers for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations


from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import (
    QApplication,
    QMessageBox,
    QPushButton,
    QToolButton,
)



class StyleMixin:
    @staticmethod
    def _mix_color(first: QColor, second: QColor, weight: float) -> QColor:
        weight = max(0.0, min(1.0, float(weight)))
        inverse = 1.0 - weight
        return QColor(
            round(first.red() * inverse + second.red() * weight),
            round(first.green() * inverse + second.green() * weight),
            round(first.blue() * inverse + second.blue() * weight),
        )

    def _apply_modern_style(self) -> None:
        palette = self.palette()
        dark_theme = palette.color(QPalette.ColorRole.Window).lightness() < 128
        colors = {
            QPalette.ColorRole.Window: "#171b22" if dark_theme else "#f4f6f8",
            QPalette.ColorRole.Base: "#222833" if dark_theme else "#ffffff",
            QPalette.ColorRole.AlternateBase: "#303949" if dark_theme else "#e8edf2",
            QPalette.ColorRole.WindowText: "#f1f5f9" if dark_theme else "#17212f",
            QPalette.ColorRole.Text: "#f1f5f9" if dark_theme else "#17212f",
            QPalette.ColorRole.Mid: "#8190a5" if dark_theme else "#65758b",
            QPalette.ColorRole.Highlight: "#a8380b",
            QPalette.ColorRole.HighlightedText: "#ffffff",
        }
        for role, color in colors.items():
            palette.setColor(role, QColor(color))
        # Stylesheet palette() lookups use the application palette on some Qt styles.
        # Set it as well as the window palette so child text and custom painting agree.
        app = QApplication.instance()
        if app is not None:
            app.setPalette(palette)
        self.setPalette(palette)
        window = palette.color(QPalette.ColorRole.Window)
        text = palette.color(QPalette.ColorRole.WindowText)
        highlight = palette.color(QPalette.ColorRole.Highlight)
        highlighted_text = palette.color(QPalette.ColorRole.HighlightedText)
        dark = window.lightness() < 128

        surface = self._mix_color(window, text, 0.13 if dark else 0.075)
        surface_hover = self._mix_color(surface, highlight, 0.24 if dark else 0.16)
        surface_pressed = self._mix_color(surface, highlight, 0.38 if dark else 0.28)
        border = self._mix_color(window, text, 0.42 if dark else 0.32)
        disabled_surface = self._mix_color(window, text, 0.07 if dark else 0.035)
        disabled_border = self._mix_color(window, text, 0.20 if dark else 0.16)
        disabled_text = self._mix_color(window, text, 0.40)

        primary = highlight
        primary_hover = self._mix_color(highlight, text, 0.10 if not dark else 0.06)
        primary_pressed = self._mix_color(highlight, text, 0.18 if not dark else 0.12)
        danger = QColor("#b91c1c")
        danger_hover = QColor("#991b1b")

        self.setStyleSheet(
            f"""
            QMainWindow,
    QMenu,
    QWidgetAction, QWidget {{
                font-size: 14px;
            }}
            QGroupBox {{
                font-weight: 700;
                border: 1px solid palette(mid);
                border-radius: 12px;
                margin-top: 10px;
                padding-top: 8px;
                background: palette(base);
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 5px;
            }}
            QTabWidget::pane {{
                border: 1px solid palette(mid);
                border-radius: 12px;
                top: -1px;
                background: palette(window);
            }}
            QTabBar::tab {{
                min-height: 28px;
                padding: 7px 13px;
                margin-right: 2px;
                border-top-left-radius: 8px;
                border-top-right-radius: 8px;
            }}
            QTabBar::tab:selected {{
                font-weight: 700;
                background: palette(base);
            }}
            QPushButton {{
                min-height: 34px;
                padding: 7px 13px;
                border: 1px solid {border.name()};
                border-radius: 9px;
                background-color: {surface.name()};
                color: {text.name()};
                font-weight: 650;
            }}
            QPushButton:hover {{
                border: 1px solid {highlight.name()};
                background-color: {surface_hover.name()};
            }}
            QPushButton:focus {{
                border: 2px solid {highlight.name()};
                padding: 6px 12px;
            }}
            QPushButton:pressed {{
                background-color: {surface_pressed.name()};
            }}
            QPushButton:checked {{
                border: 2px solid {highlight.name()};
                padding: 6px 12px;
                background-color: {surface_pressed.name()};
            }}
            QPushButton:disabled {{
                color: {disabled_text.name()};
                border: 1px solid {disabled_border.name()};
                background-color: {disabled_surface.name()};
            }}
            QPushButton[buttonRole="primary"] {{
                border: 1px solid {primary.name()};
                background-color: {primary.name()};
                color: {highlighted_text.name()};
                font-weight: 750;
            }}
            QPushButton[buttonRole="primary"]:hover {{
                border-color: {primary_hover.name()};
                background-color: {primary_hover.name()};
            }}
            QPushButton[buttonRole="primary"]:pressed {{
                background-color: {primary_pressed.name()};
            }}
            QPushButton[buttonRole="primary"]:disabled {{
                border-color: {disabled_border.name()};
                background-color: {disabled_surface.name()};
                color: {disabled_text.name()};
            }}
            QPushButton[buttonRole="danger"] {{
                border: 1px solid {danger.name()};
                background-color: {danger.name()};
                color: white;
                font-weight: 800;
            }}
            QPushButton[buttonRole="danger"]:hover {{
                border-color: {danger_hover.name()};
                background-color: {danger_hover.name()};
            }}
            QPushButton[buttonRole="danger"]:disabled {{
                border-color: {disabled_border.name()};
                background-color: {disabled_surface.name()};
                color: {disabled_text.name()};
            }}
            QToolButton#helpButton {{
                min-width: 24px;
                max-width: 24px;
                min-height: 24px;
                max-height: 24px;
                border: 1px solid {border.name()};
                border-radius: 12px;
                background-color: {surface.name()};
                color: {text.name()};
                font-weight: 800;
            }}
            QToolButton#helpButton:hover {{
                border-color: {highlight.name()};
                background-color: {surface_hover.name()};
            }}
            QComboBox#cameraDeviceCombo {{
                min-height: 34px;
                padding: 5px 34px 5px 9px;
                border: 2px solid {border.name()};
                border-radius: 8px;
                background-color: {surface.name()};
                color: {text.name()};
                font-weight: 650;
            }}
            QComboBox#cameraDeviceCombo:hover {{
                border-color: {highlight.name()};
                background-color: {surface_hover.name()};
            }}
            QComboBox#cameraDeviceCombo::drop-down {{
                width: 30px;
                border-left: 1px solid {border.name()};
            }}
            QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QTextEdit {{
                min-height: 27px;
                padding: 3px 6px;
                border: 1px solid palette(mid);
                border-radius: 7px;
                background: palette(base);
            }}
            QListWidget {{
                border: 1px solid palette(mid);
                border-radius: 9px;
                background: palette(base);
                padding: 4px;
            }}
            QProgressBar {{
                min-height: 18px;
                border: 1px solid palette(mid);
                border-radius: 7px;
                text-align: center;
                background: palette(alternate-base);
            }}
            QProgressBar::chunk {{
                border-radius: 6px;
                background: palette(highlight);
            }}
            QScrollArea {{
                border: 0;
                background: transparent;
            }}
            """
        )

    def _style_action_buttons(self) -> None:
        primary_names = (
            "connect_button",
            "leader_connect_button",
            "run_calibration_button",
            "camera_apply_button",
            "camera_toggle_button",
            "teleop_button",
            "save_point_button",
            "record_button",
            "save_edited_trajectory_button",
            "save_sequence_button",
            "run_sequence_button",
            "move_joints_button",
            "absolute_move_button",
        )
        for name in primary_names:
            button = getattr(self, name, None)
            if isinstance(button, QPushButton):
                button.setProperty("buttonRole", "primary")

        for name in ("stop_button", "stop_sequence_button"):
            button = getattr(self, name, None)
            if isinstance(button, QPushButton):
                button.setProperty("buttonRole", "danger")
                button.setStyleSheet("")

        for button in self.findChildren(QPushButton):
            button.setCursor(Qt.CursorShape.PointingHandCursor)

        # Dynamic-property selectors are evaluated when the stylesheet is applied.
        # Reapply after all tabs/buttons have been constructed and roles assigned.
        self._apply_modern_style()

    def _help_button(self, title: str, text: str) -> QToolButton:
        button = QToolButton()
        button.setObjectName("helpButton")
        button.setText("?")
        button.setToolTip(text)
        button.clicked.connect(
            lambda _checked=False, t=title, body=text: QMessageBox.information(
                self, t, body
            )
        )
        return button
