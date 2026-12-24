"""Camera tab and preview handling for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

import os
from dataclasses import replace

from PySide6.QtCore import Qt
from PySide6.QtGui import QPixmap
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.camera import CameraSettings, discover_camera_devices


class CamerasMixin:
    def _sync_camera_manager(self) -> None:
        if hasattr(self, "_camera_manager"):
            self._camera_manager.sync(self._workstation_profile.cameras)

    def _camera_name(self) -> str:
        if hasattr(self, "camera_profile_combo"):
            name = self.camera_profile_combo.currentText().strip()
            if name:
                return name
        return self._workstation_profile.selected_camera or next(
            iter(self._workstation_profile.cameras)
        )

    def _teleop_camera_name(self) -> str:
        if hasattr(self, "teleop_camera_combo"):
            name = self.teleop_camera_combo.currentText().strip()
            if name:
                return name
        return self._camera_name()

    def _camera_is_connected(self, name: str) -> bool:
        return bool(self._camera_status_by_name.get(name, {}).get("connected"))

    def _camera_is_running(self, name: str) -> bool:
        status = self._camera_status_by_name.get(name, {})
        return bool(status.get("connected") or status.get("recovering"))

    @staticmethod
    def _camera_device_label(device: str) -> str:
        text = str(device).strip()
        name = text.rsplit("/", 1)[-1]
        if name.startswith("usb-"):
            name = name[4:]
        if name.endswith("-video-index0"):
            name = name[: -len("-video-index0")]
        friendly = name.replace("_", " ").strip()
        return f"{friendly}  ·  {text}" if friendly and friendly != text else text

    def _set_camera_device_choices(
        self,
        devices: list[str],
        *,
        selected_device: str | None = None,
    ) -> None:
        selected = str(selected_device or "").strip()
        self.camera_device_combo.blockSignals(True)
        self.camera_device_combo.clear()
        for device in devices:
            self.camera_device_combo.addItem(self._camera_device_label(device), device)
        if selected:
            index = self.camera_device_combo.findData(selected)
            if index < 0:
                self.camera_device_combo.addItem(self._camera_device_label(selected), selected)
                index = self.camera_device_combo.findData(selected)
            self.camera_device_combo.setCurrentIndex(index)
        elif devices:
            self.camera_device_combo.setCurrentIndex(0)
        self.camera_device_combo.blockSignals(False)

    def _camera_device_value(self) -> str:
        data = self.camera_device_combo.currentData()
        return str(data if data is not None else self.camera_device_combo.currentText()).strip()

    def _refresh_camera_profile_choices(self, selected: str | None = None) -> None:
        names = list(self._workstation_profile.cameras)
        selected = selected or self._workstation_profile.selected_camera
        for combo_name in ("camera_profile_combo", "teleop_camera_combo"):
            combo = getattr(self, combo_name, None)
            if combo is None:
                continue
            current = combo.currentText().strip()
            combo.blockSignals(True)
            combo.clear()
            combo.addItems(names)
            target = selected or current
            if target and combo.findText(target) >= 0:
                combo.setCurrentText(target)
            combo.blockSignals(False)
        if hasattr(self, "teleop_camera_grid"):
            self._rebuild_teleop_camera_grid()

    def _new_camera_preview_label(self, *, minimum_height: int = 240) -> QLabel:
        preview = QLabel("Camera preview is stopped.")
        preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        preview.setMinimumHeight(minimum_height)
        preview.setStyleSheet(
            "background: #111827; color: #d1d5db; border-radius: 10px; padding: 8px;"
        )
        return preview

    def _build_camera_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(9)

        settings_box = QGroupBox("Camera setup")
        settings_box.setMaximumWidth(820)
        self.camera_settings_box = settings_box
        grid = QGridLayout(settings_box)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(8)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)

        grid.addWidget(QLabel("Camera"), 0, 0)
        self.camera_profile_combo = QComboBox()
        self.camera_profile_combo.setMinimumWidth(180)
        self.camera_profile_combo.addItems(list(self._workstation_profile.cameras))
        if self._workstation_profile.selected_camera:
            self.camera_profile_combo.setCurrentText(
                self._workstation_profile.selected_camera
            )
        self.camera_profile_combo.currentTextChanged.connect(
            self._select_camera_profile
        )
        grid.addWidget(self.camera_profile_combo, 0, 1)

        grid.addWidget(QLabel("Name"), 0, 2)
        self.camera_name_edit = QLineEdit(self._loaded_camera_name)
        self.camera_name_edit.setMaximumWidth(240)
        self.camera_name_edit.setPlaceholderText("overhead, wrist, side...")
        grid.addWidget(self.camera_name_edit, 0, 3)

        camera_profile_actions = QHBoxLayout()
        self.camera_new_button = QPushButton("New camera")
        self.camera_new_button.clicked.connect(self._new_camera_profile)
        camera_profile_actions.addWidget(self.camera_new_button)
        self.camera_delete_button = QPushButton("Delete")
        self.camera_delete_button.clicked.connect(self._delete_camera_profile)
        camera_profile_actions.addWidget(self.camera_delete_button)
        camera_profile_actions.addWidget(
            self._help_button(
                "Named cameras",
                "Each name maps to one physical USB/UVC device and its capture settings. "
                "Use names such as overhead and wrist. Multiple named cameras may stream "
                "at the same time, but a physical device can belong to only one profile. "
                "The same names are available to CLI and agent camera commands.",
            )
        )
        grid.addLayout(camera_profile_actions, 0, 4, 1, 2)

        grid.addWidget(QLabel("USB device"), 1, 0)
        self.camera_device_combo = QComboBox()
        self.camera_device_combo.setObjectName("cameraDeviceCombo")
        self.camera_device_combo.setEditable(False)
        self.camera_device_combo.setMinimumContentsLength(28)
        self.camera_device_combo.setMaximumWidth(610)
        self.camera_device_combo.setToolTip(
            "Choose a discovered physical camera. Linux stable /dev/v4l/by-id paths "
            "are preferred so the same logical camera survives reboot/replugging."
        )
        if self._camera_settings.device:
            self._set_camera_device_choices(
                [self._camera_settings.device],
                selected_device=self._camera_settings.device,
            )
        grid.addWidget(self.camera_device_combo, 1, 1, 1, 4)
        self.camera_refresh_button = QPushButton("Find cameras")
        self.camera_refresh_button.setToolTip(
            "Refresh the device dropdown from cameras currently visible to Linux."
        )
        self.camera_refresh_button.clicked.connect(self._refresh_camera_devices)
        grid.addWidget(self.camera_refresh_button, 1, 5)

        grid.addWidget(QLabel("Resolution"), 2, 0)
        resolution = QHBoxLayout()
        self.camera_width_spin = QSpinBox()
        self.camera_width_spin.setRange(160, 7680)
        self.camera_width_spin.setMaximumWidth(120)
        resolution.addWidget(self.camera_width_spin)
        resolution.addWidget(QLabel("×"))
        self.camera_height_spin = QSpinBox()
        self.camera_height_spin.setRange(120, 4320)
        self.camera_height_spin.setMaximumWidth(120)
        resolution.addWidget(self.camera_height_spin)
        resolution.addStretch(1)
        grid.addLayout(resolution, 2, 1)

        grid.addWidget(QLabel("FPS"), 2, 2)
        self.camera_fps_spin = QDoubleSpinBox()
        self.camera_fps_spin.setRange(1.0, 240.0)
        self.camera_fps_spin.setDecimals(1)
        self.camera_fps_spin.setMaximumWidth(120)
        grid.addWidget(self.camera_fps_spin, 2, 3)

        grid.addWidget(QLabel("FourCC"), 2, 4)
        self.camera_fourcc_edit = QLineEdit()
        self.camera_fourcc_edit.setMaxLength(4)
        self.camera_fourcc_edit.setMaximumWidth(100)
        grid.addWidget(self.camera_fourcc_edit, 2, 5)

        camera_flags = QHBoxLayout()
        self.camera_mirror_check = QCheckBox("Mirror horizontally")
        camera_flags.addWidget(self.camera_mirror_check)
        self.camera_auto_start_check = QCheckBox("Auto-start with GUI")
        camera_flags.addWidget(self.camera_auto_start_check)
        camera_flags.addStretch(1)
        grid.addLayout(camera_flags, 3, 1, 1, 5)

        grid.addWidget(QLabel("Snapshot folder"), 4, 0)
        self.camera_snapshot_dir_edit = QLineEdit()
        grid.addWidget(self.camera_snapshot_dir_edit, 4, 1, 1, 5)

        action_row = QHBoxLayout()
        self.camera_apply_button = QPushButton("Save camera")
        self.camera_apply_button.clicked.connect(self._apply_camera_settings)
        action_row.addWidget(self.camera_apply_button)
        self.camera_toggle_button = QPushButton("Start selected")
        self.camera_toggle_button.clicked.connect(self._toggle_camera_stream)
        action_row.addWidget(self.camera_toggle_button)
        self.camera_start_all_button = QPushButton("Start all")
        self.camera_start_all_button.clicked.connect(self._start_all_cameras)
        action_row.addWidget(self.camera_start_all_button)
        self.camera_stop_all_button = QPushButton("Stop all")
        self.camera_stop_all_button.clicked.connect(self._stop_all_cameras)
        action_row.addWidget(self.camera_stop_all_button)
        self.camera_capture_button = QPushButton("Capture selected")
        self.camera_capture_button.clicked.connect(self._capture_camera_frame)
        action_row.addWidget(self.camera_capture_button)
        action_row.addStretch(1)
        grid.addLayout(action_row, 5, 0, 1, 6)

        self.camera_status = QLabel()
        self.camera_status.setWordWrap(True)
        grid.addWidget(self.camera_status, 6, 0, 1, 6)

        settings_row = QHBoxLayout()
        settings_row.addWidget(settings_box)
        settings_row.addStretch(1)
        layout.addLayout(settings_row)

        preview_heading = QHBoxLayout()
        preview_heading.addWidget(QLabel("Live camera views"))
        preview_heading.addStretch(1)
        preview_heading.addWidget(
            self._help_button(
                "Camera views",
                "Every saved camera gets its own preview card. One camera fills the "
                "preview area; two split side-by-side; three or more use a two-column "
                "grid. Start all cameras to watch the full bench at once.",
            )
        )
        layout.addLayout(preview_heading)

        self.camera_preview_container = QWidget()
        self.camera_preview_grid = QGridLayout(self.camera_preview_container)
        self.camera_preview_grid.setContentsMargins(0, 0, 0, 0)
        self.camera_preview_grid.setHorizontalSpacing(9)
        self.camera_preview_grid.setVerticalSpacing(9)
        self.camera_preview_labels: dict[str, QLabel] = {}
        self.camera_preview_cards: dict[str, QGroupBox] = {}
        self.camera_preview_status_labels: dict[str, QLabel] = {}
        layout.addWidget(self.camera_preview_container, 0)
        layout.addStretch(1)

        self._rebuild_camera_preview_grid()
        self._load_camera_profile_controls(self._camera_name())
        self._refresh_camera_devices()
        return page

    def _clear_layout(self, layout: QGridLayout) -> None:
        while layout.count():
            item = layout.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()
            child = item.layout()
            if child is not None:
                while child.count():
                    nested = child.takeAt(0)
                    if nested.widget() is not None:
                        nested.widget().deleteLater()

    def _set_preview_image(self, preview: QLabel, image: object) -> None:
        if not hasattr(image, "isNull") or image.isNull():
            return
        pixmap = QPixmap.fromImage(image)
        scaled = pixmap.scaled(
            max(preview.width(), 1),
            max(preview.height(), 1),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation,
        )
        preview.setPixmap(scaled)

    def _camera_card_status(self, name: str) -> str:
        values = self._camera_status_by_name.get(name, {})
        settings = self._workstation_profile.cameras.get(name)
        if bool(values.get("recovering")):
            if bool(values.get("device_missing")):
                waited = float(values.get("waited_s", 0.0) or 0.0)
                timeout = float(values.get("wait_timeout_s", 0.0) or 0.0)
                if timeout > 0.0:
                    return f"Waiting for device · {waited:.0f}/{timeout:.0f} s"
                return "Waiting for device to return…"
            dropped = int(values.get("dropped_frames", 0) or 0)
            limit = int(values.get("drop_limit", 0) or 0)
            if dropped and limit:
                return f"Recovering · dropped frame {dropped}/{limit}"
            attempt = int(values.get("open_attempt", 0) or 0)
            attempt_limit = int(values.get("open_attempt_limit", 0) or 0)
            if attempt and attempt_limit:
                return f"Recovering · reopen {attempt}/{attempt_limit}"
            cycle = int(values.get("recovery_cycle", 0) or 0)
            cycle_limit = int(values.get("recovery_cycle_limit", 0) or 0)
            if cycle and cycle_limit:
                return f"Recovering · stream reset {cycle}/{cycle_limit}"
            return "Recovering camera stream…"
        if bool(values.get("connected")):
            width = values.get("width", "?")
            height = values.get("height", "?")
            fps = float(values.get("fps", 0.0) or 0.0)
            capture_fps = float(values.get("capture_fps", 0.0) or 0.0)
            age_ms = float(values.get("preview_age_ms", 0.0) or 0.0)
            superseded = int(values.get("preview_superseded", 0) or 0)
            rate = f"{fps:.1f} FPS"
            if capture_fps > 0.0:
                rate += f" capture {capture_fps:.1f}"
            return (
                f"Live · {width}×{height} @ {rate} · age {age_ms:.0f} ms · "
                f"coalesced {superseded}"
            )
        if values.get("error"):
            return f"Stopped · {values['error']}"
        device = settings.device if settings is not None else ""
        short_device = device.rsplit("/", 1)[-1] if device else "device not assigned"
        return f"Stopped · {short_device}"

    def _refresh_camera_preview_card(self, name: str) -> None:
        card = getattr(self, "camera_preview_cards", {}).get(name)
        status = getattr(self, "camera_preview_status_labels", {}).get(name)
        if card is not None:
            values = self._camera_status_by_name.get(name, {})
            state = (
                "WAITING"
                if bool(values.get("recovering")) and bool(values.get("device_missing"))
                else "RECOVERING"
                if bool(values.get("recovering"))
                else "LIVE"
                if self._camera_is_connected(name)
                else "STOPPED"
            )
            selected = " · selected" if name == self._camera_name() else ""
            card.setTitle(f"{name} · {state}{selected}")
        if status is not None:
            status.setText(self._camera_card_status(name))

    def _rebuild_camera_preview_grid(self) -> None:
        if not hasattr(self, "camera_preview_grid"):
            return
        self._clear_layout(self.camera_preview_grid)
        self.camera_preview_labels = {}
        self.camera_preview_cards = {}
        self.camera_preview_status_labels = {}

        names = list(self._workstation_profile.cameras)
        columns = 1 if len(names) <= 1 else 2
        if len(names) <= 1:
            minimum_height, maximum_height = 300, 360
        elif len(names) == 2:
            minimum_height, maximum_height = 170, 240
        else:
            minimum_height, maximum_height = 140, 190

        for index, name in enumerate(names):
            card = QGroupBox(name)
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(7, 8, 7, 7)
            card_layout.setSpacing(4)
            preview = self._new_camera_preview_label(minimum_height=minimum_height)
            preview.setMaximumHeight(maximum_height)
            preview.setText("Start camera")
            status = QLabel(self._camera_card_status(name))
            status.setWordWrap(False)
            status.setStyleSheet(
                "font-size: 10px; color: palette(text); padding: 1px 3px;"
            )
            card_layout.addWidget(preview)
            card_layout.addWidget(status)
            card.setMaximumHeight(maximum_height + 70)
            row, column = divmod(index, columns)
            self.camera_preview_grid.addWidget(card, row, column)
            self.camera_preview_grid.setColumnStretch(column, 1)
            self.camera_preview_grid.setRowStretch(row, 0)
            self.camera_preview_labels[name] = preview
            self.camera_preview_cards[name] = card
            self.camera_preview_status_labels[name] = status
            cached = self._camera_latest_images.get(name)
            if cached is not None:
                self._set_preview_image(preview, cached)
            self._refresh_camera_preview_card(name)

        selected = self._camera_name() if names else ""
        selected_preview = self.camera_preview_labels.get(selected)
        if selected_preview is None and self.camera_preview_labels:
            selected_preview = next(iter(self.camera_preview_labels.values()))
        self.camera_preview = selected_preview or self._new_camera_preview_label()

    def _refresh_teleop_camera_card(self, name: str) -> None:
        card = getattr(self, "teleop_camera_cards", {}).get(name)
        status = getattr(self, "teleop_camera_status_labels", {}).get(name)
        if card is None or status is None:
            return
        values = self._camera_status_by_name.get(name, {})
        state = (
            "WAITING"
            if bool(values.get("recovering")) and bool(values.get("device_missing"))
            else "RECOVERING"
            if bool(values.get("recovering"))
            else "LIVE"
            if self._camera_is_connected(name)
            else "STOPPED"
        )
        card.setTitle(f"{name} · {state}")
        status.setText(self._camera_card_status(name))

    def _rebuild_teleop_camera_grid(self) -> None:
        if not hasattr(self, "teleop_camera_grid"):
            return
        self._clear_layout(self.teleop_camera_grid)
        self.teleop_camera_previews = {}
        self.teleop_camera_cards = {}
        self.teleop_camera_status_labels = {}

        names = list(self._workstation_profile.cameras)
        columns = 1 if len(names) <= 1 else 2
        minimum_height, maximum_height = (
            (220, 300) if len(names) <= 2 else (150, 210)
        )
        for index, name in enumerate(names):
            card = QGroupBox(name)
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(6, 8, 6, 6)
            card_layout.setSpacing(4)
            preview = self._new_camera_preview_label(minimum_height=minimum_height)
            preview.setMaximumHeight(maximum_height)
            status = QLabel(self._camera_card_status(name))
            status.setWordWrap(False)
            status.setStyleSheet(
                "font-size: 10px; color: palette(text); padding: 1px 3px;"
            )
            card_layout.addWidget(preview)
            card_layout.addWidget(status)
            row, column = divmod(index, columns)
            self.teleop_camera_grid.addWidget(card, row, column)
            self.teleop_camera_grid.setColumnStretch(column, 1)
            self.teleop_camera_previews[name] = preview
            self.teleop_camera_cards[name] = card
            self.teleop_camera_status_labels[name] = status
            cached = self._camera_latest_images.get(name)
            if cached is not None:
                self._set_preview_image(preview, cached)
            self._refresh_teleop_camera_card(name)

        selected = self._teleop_camera_name() if names else ""
        selected_preview = self.teleop_camera_previews.get(selected)
        if selected_preview is None and self.teleop_camera_previews:
            selected_preview = next(iter(self.teleop_camera_previews.values()))
        self.teleop_camera_preview = (
            selected_preview or self._new_camera_preview_label(minimum_height=220)
        )

    def _start_all_teleop_cameras(self) -> None:
        """Start configured camera sessions without rewriting Camera-tab settings."""
        self._camera_manager.start_all()
        for name, status in self.teleop_camera_status_labels.items():
            if not self._camera_is_running(name):
                status.setText(f"Opening · {name}…")

    def _load_camera_profile_controls(self, name: str) -> None:
        if name not in self._workstation_profile.cameras:
            return
        settings = self._workstation_profile.cameras[name]
        self._loaded_camera_name = name
        self._camera_settings = settings
        self.camera_name_edit.setText(name)

        current_device = settings.device
        discovered = [
            str(self.camera_device_combo.itemData(index))
            for index in range(self.camera_device_combo.count())
            if self.camera_device_combo.itemData(index) is not None
        ]
        self._set_camera_device_choices(discovered, selected_device=current_device)

        self.camera_width_spin.setValue(settings.width)
        self.camera_height_spin.setValue(settings.height)
        self.camera_fps_spin.setValue(settings.fps)
        self.camera_fourcc_edit.setText(settings.fourcc)
        self.camera_mirror_check.setChecked(settings.mirror)
        self.camera_auto_start_check.setChecked(settings.auto_start)
        self.camera_snapshot_dir_edit.setText(settings.snapshot_dir)
        self._refresh_camera_display(name)

    def _select_camera_profile(self, name: str) -> None:
        name = str(name).strip()
        if not name or name not in self._workstation_profile.cameras:
            return
        self._workstation_profile = replace(
            self._workstation_profile,
            selected_camera=name,
        ).validated()
        self._workstation_profile = self._workstation_store.save(
            self._workstation_profile
        )
        self._load_camera_profile_controls(name)
        if hasattr(self, "camera_preview_labels"):
            self.camera_preview = self.camera_preview_labels.get(
                name, self.camera_preview
            )
            for camera_name in self.camera_preview_cards:
                self._refresh_camera_preview_card(camera_name)

    def _new_camera_profile(self) -> None:
        index = 1
        existing = set(self._workstation_profile.cameras)
        while f"camera-{index}" in existing:
            index += 1
        name = f"camera-{index}"
        used_devices = {
            settings.device for settings in self._workstation_profile.cameras.values()
        }
        try:
            discovered = discover_camera_devices()
        except Exception:
            discovered = []
        device = next(
            (candidate for candidate in discovered if candidate not in used_devices),
            "",
        )
        self._loaded_camera_name = ""
        self._camera_settings = CameraSettings(device=device)
        self.camera_name_edit.setText(name)
        discovered = [
            str(self.camera_device_combo.itemData(index))
            for index in range(self.camera_device_combo.count())
            if self.camera_device_combo.itemData(index) is not None
        ]
        if device and device not in discovered:
            discovered.append(device)
        self._set_camera_device_choices(discovered, selected_device=device)
        self.camera_width_spin.setValue(self._camera_settings.width)
        self.camera_height_spin.setValue(self._camera_settings.height)
        self.camera_fps_spin.setValue(self._camera_settings.fps)
        self.camera_fourcc_edit.setText(self._camera_settings.fourcc)
        self.camera_mirror_check.setChecked(False)
        self.camera_auto_start_check.setChecked(False)
        self.camera_snapshot_dir_edit.setText(self._camera_settings.snapshot_dir)
        self.camera_status.setText(
            "New camera profile · choose a device from the USB device dropdown and press Save camera."
        )

    def _delete_camera_profile(self) -> None:
        name = self._camera_name()
        if len(self._workstation_profile.cameras) <= 1:
            QMessageBox.information(
                self,
                "Keep one camera profile",
                "Rename the existing profile instead of deleting the final camera entry.",
            )
            return
        answer = QMessageBox.question(
            self,
            "Delete camera profile?",
            f"Delete the saved camera profile {name!r}? No image files are deleted.",
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        self._workstation_profile = self._workstation_profile.without_camera(name)
        self._workstation_profile = self._workstation_store.save(
            self._workstation_profile
        )
        self._sync_camera_manager()
        self._refresh_camera_profile_choices(self._workstation_profile.selected_camera)
        self._rebuild_camera_preview_grid()
        self._load_camera_profile_controls(self._camera_name())

    def _refresh_camera_devices(self) -> None:
        current = self._camera_device_value()
        try:
            devices = discover_camera_devices()
        except Exception as exc:
            self._on_camera_error(self._camera_name(), str(exc))
            return

        migration_note = ""
        selected = current
        if current and current.startswith("/"):
            current_real = os.path.realpath(current)
            stable_match = next(
                (
                    device
                    for device in devices
                    if device.startswith("/")
                    and os.path.realpath(device) == current_real
                ),
                None,
            )
            if stable_match and stable_match != current:
                selected = stable_match
                migration_note = (
                    f"Mapped {current} to stable camera ID; press Save camera to keep it. "
                )

        if selected and selected not in devices:
            devices = [*devices, selected]
        self._set_camera_device_choices(devices, selected_device=selected)

        assigned_by_real = {
            os.path.realpath(settings.device): name
            for name, settings in self._workstation_profile.cameras.items()
            if settings.device.startswith("/")
        }
        if devices:
            labels = []
            for device in devices:
                owner = (
                    assigned_by_real.get(os.path.realpath(device), "unassigned")
                    if device.startswith("/")
                    else "unassigned"
                )
                short = self._camera_device_label(device).split("  ·  ", 1)[0]
                labels.append(f"{short} ({owner})")
            self.camera_status.setText(
                migration_note
                + f"Found {len(devices)} camera device(s): "
                + ", ".join(labels)
            )
        else:
            self.camera_status.setText(
                "No camera devices found. Reconnect the camera or configure a device path through the CLI."
            )

    def _camera_settings_from_controls(self) -> CameraSettings:
        return self._camera_settings.with_overrides(
            device=self._camera_device_value(),
            width=self.camera_width_spin.value(),
            height=self.camera_height_spin.value(),
            fps=self.camera_fps_spin.value(),
            fourcc=self.camera_fourcc_edit.text().strip(),
            mirror=self.camera_mirror_check.isChecked(),
            auto_start=self.camera_auto_start_check.isChecked(),
            snapshot_dir=self.camera_snapshot_dir_edit.text().strip(),
        )

    def _apply_camera_settings(self) -> None:
        try:
            name = self.camera_name_edit.text().strip()
            if not name:
                raise ValueError("camera name cannot be empty")
            settings = self._camera_settings_from_controls()
            profile = self._workstation_profile
            old_name = self._loaded_camera_name
            if old_name and old_name != name and old_name in profile.cameras:
                profile = profile.renamed_camera(old_name, name)
            profile = profile.with_camera(name, settings, select=True)
            self._workstation_profile = self._workstation_store.save(profile)
            self._camera_settings = settings
            self._loaded_camera_name = name
            self._sync_camera_manager()
            self._refresh_camera_profile_choices(name)
            self._rebuild_camera_preview_grid()
            if settings.auto_start and hasattr(self, "_camera_manager"):
                self._camera_manager.start(name)
        except Exception as exc:
            self._on_camera_error(self.camera_name_edit.text().strip() or "camera", str(exc))
            return
        self.camera_status.setText(
            f"Saved {name!r} · {settings.device} · {settings.width}×{settings.height} "
            f"@ {settings.fps:g} FPS · {settings.fourcc}"
        )
        self._log(f"Camera profile saved: {name} -> {settings.device}")

    def _camera_status_text(self, name: str) -> str:
        status = self._camera_status_by_name.get(name, {})
        settings = self._workstation_profile.cameras.get(name)
        if bool(status.get("recovering")):
            if bool(status.get("device_missing")):
                waited = float(status.get("waited_s", 0.0) or 0.0)
                timeout = float(status.get("wait_timeout_s", 0.0) or 0.0)
                return (
                    f"Waiting for device · {name} · {waited:.0f}/{timeout:.0f} s"
                    if timeout > 0.0
                    else f"Waiting for device · {name}"
                )
            warning = str(status.get("warning") or "camera stream recovering")
            return f"Recovering · {name} · {warning}"
        if bool(status.get("connected")):
            return (
                f"Live · {name} · {status.get('device', settings.device if settings else '?')} · "
                f"{status.get('width', '?')}×{status.get('height', '?')} "
                f"@ {float(status.get('fps', 0.0)):.1f} FPS"
            )
        device = settings.device if settings is not None else "unconfigured"
        text = f"Stopped · {name} · {device}"
        if status.get("error"):
            text += f" · {status['error']}"
        return text

    def _refresh_camera_display(self, name: str) -> None:
        if hasattr(self, "camera_status") and name == self._camera_name():
            self.camera_status.setText(self._camera_status_text(name))
            self.camera_toggle_button.setText(
                "Stop selected" if self._camera_is_running(name) else "Start selected"
            )
        if hasattr(self, "teleop_camera_cards") and name in self.teleop_camera_cards:
            self._refresh_teleop_camera_card(name)
        if hasattr(self, "camera_preview_cards") and name in self.camera_preview_cards:
            self._refresh_camera_preview_card(name)

    def _toggle_camera_stream(self) -> None:
        name = self._camera_name()
        if self._camera_is_running(name):
            self._camera_manager.stop(name)
            return
        self._apply_camera_settings()
        name = self._camera_name()
        self._camera_manager.start(name)
        self.camera_status.setText(f"Opening {name}…")

    def _start_all_cameras(self) -> None:
        self._apply_camera_settings()
        self._camera_manager.start_all()

    def _stop_all_cameras(self) -> None:
        self._camera_manager.stop_all()

    def _capture_camera_frame(self, name: str | None = None) -> None:
        selected = name or self._camera_name()
        if selected == self._camera_name():
            self._apply_camera_settings()
            selected = self._camera_name()
        self._camera_manager.request_snapshot(selected)
        if not self._camera_is_running(selected):
            self._camera_manager.start(selected)
        if hasattr(self, "camera_status") and selected == self._camera_name():
            self.camera_status.setText(f"Capturing fresh frame from {selected}…")
        if hasattr(self, "teleop_camera_status") and selected == self._teleop_camera_name():
            self.teleop_camera_status.setText(
                f"Capturing fresh frame from {selected}…"
            )

    def _capture_teleop_camera_frame(self) -> None:
        self._capture_camera_frame(self._teleop_camera_name())

    def _on_teleop_camera_changed(self, name: str) -> None:
        name = str(name).strip()
        if not name:
            return
        preview = getattr(self, "teleop_camera_previews", {}).get(name)
        if preview is not None:
            self.teleop_camera_preview = preview
        self._refresh_camera_display(name)
