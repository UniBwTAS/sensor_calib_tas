# coding=utf-8
from __future__ import print_function

import html
import math
import os
import re
from datetime import datetime
from PyQt5 import uic

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtWidgets import QWidget, QHeaderView, QAction, QApplication, QFileDialog
from rqt_gui_py.plugin import Plugin

from .ros_compat import (
    ROS_VERSION,
    Residuals, UseResiduals, UseResidual, EstimatedPoses, OptimizeSensorPoses,
    OptimizeSensorPose, Reset, DetectionStati, DetectionStatus, MeasurementIndex, MeasurementIndices,
    UtmPoint,
    String, Empty, Bool,
    create_publisher, create_subscriber, publish, loginfo, logwarn, now_sec, stamp_to_sec, get_package_path,
    get_remote_parameter, get_topic_names
)
from scipy.spatial.transform import Rotation

if ROS_VERSION == "2":
    from .ros_compat import init_node
    init_node("rqt_sensor_calib")


class Dispatcher(QtCore.QObject):
    residuals_msg = QtCore.pyqtSignal(object)
    overall_residuals_msg = QtCore.pyqtSignal(object)
    board_poses_msg = QtCore.pyqtSignal(object)
    sensor_poses_msg = QtCore.pyqtSignal(object)
    detection_status_msg = QtCore.pyqtSignal(object)
    measurement_indices_msg = QtCore.pyqtSignal(object)
    lidar_status_msg = QtCore.pyqtSignal(str, str)
    utm_origin_msg = QtCore.pyqtSignal(object)


class MyTableModel(QtCore.QAbstractTableModel):
    def __init__(self, parent=None, *args):
        super(MyTableModel, self).__init__()
        self.header_labels = []

    def columnCount(self, parent=QtCore.QModelIndex()):
        return len(self.header_labels)

    def headerData(self, section, orientation, role):
        if role == QtCore.Qt.DisplayRole:
            if orientation == QtCore.Qt.Horizontal:
                return QtCore.QVariant(self.header_labels[section])

        return QtCore.QAbstractTableModel.headerData(self, section, orientation, role)

    def flags(self, index):
        return QtCore.Qt.ItemIsSelectable | QtCore.Qt.ItemIsEnabled


class ResidualsTableModel(MyTableModel):
    def __init__(self, parent=None, *args):
        super(ResidualsTableModel, self).__init__()
        self.residual_groups = []
        self.header_labels = ["Sensor", "Board", "Unit", "RMSE", "Min.", "Max.", "Count"]

    def update(self, msg):
        if QApplication.mouseButtons() == QtCore.Qt.NoButton:
            self.beginResetModel()
            self.residual_groups = msg.residual_groups
            self.endResetModel()

            self.layoutChanged.emit()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.residual_groups)

    def data(self, index, role=QtCore.Qt.DisplayRole):
        col = index.column()
        row = index.row()

        residual_group = self.residual_groups[row]

        if role == QtCore.Qt.EditRole:
            if col == 0:
                return residual_group.group
            elif col == 1:
                return residual_group.name
            elif col == 2:
                return residual_group.unit
            elif col == 3:
                return residual_group.rmse
            elif col == 4:
                return residual_group.min_residual
            elif col == 5:
                return residual_group.max_residual
            elif col == 6:
                return residual_group.count

        if role == QtCore.Qt.DisplayRole:
            if col == 0:
                return residual_group.group
            elif col == 1:
                return residual_group.name
            elif col == 2:
                return residual_group.unit
            elif col == 3:
                return "%.3f" % residual_group.rmse
            elif col == 4:
                return "%.3f" % residual_group.min_residual
            elif col == 5:
                return "%.3f" % residual_group.max_residual
            elif col == 6:
                return str(residual_group.count)

        #  Fallback
        return QtCore.QVariant()


class ResidualsTableModelWithCheckbox(ResidualsTableModel):
    def __init__(self, parent=None, *args):
        super(ResidualsTableModelWithCheckbox, self).__init__()
        self.header_labels.append("Use")
        self.use = {}
        self.use_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/measurements_to_use',
                                       UseResiduals,
                                       queue_size=1)

    def setData(self, index, value, role):
        if not index.isValid():
            return False

        if role == QtCore.Qt.CheckStateRole:
            row = index.row()
            residual_group = self.residual_groups[row]

            self.beginResetModel()
            self.use[(residual_group.group, residual_group.name)] = value == QtCore.Qt.Checked
            self.endResetModel()

            self.layoutChanged.emit()

            msg = UseResiduals()
            for r in self.residual_groups:
                r_msg = UseResidual()
                r_msg.group = r.group
                r_msg.name = r.name

                if (r.group, r.name) not in self.use:
                    self.use[(r.group, r.name)] = True

                r_msg.use = self.use[(r.group, r.name)]
                msg.use_residuals.append(r_msg)
            self.use_pub.publish(msg)

        return ResidualsTableModel.setData(self, index, value, role)

    def data(self, index, role=QtCore.Qt.DisplayRole):
        if role == QtCore.Qt.CheckStateRole:
            col = index.column()
            row = index.row()
            if col == 7:
                residual_group = self.residual_groups[row]
                if not (residual_group.group, residual_group.name) in self.use:
                    self.use[(residual_group.group, residual_group.name)] = True
                if self.use[(residual_group.group, residual_group.name)]:
                    return QtCore.Qt.Checked
                else:
                    return QtCore.Qt.Unchecked

        #  Fallback
        return ResidualsTableModel.data(self, index, role)

    def flags(self, index):
        col = index.column()
        if col == 7:
            return QtCore.Qt.ItemIsUserCheckable | ResidualsTableModel.flags(self, index)
        else:
            return ResidualsTableModel.flags(self, index)


class OptimizePoseDelegate(QtWidgets.QStyledItemDelegate):
    def __init__(self, parent=None):
        super().__init__(parent)

    def createEditor(self, parent, option, index):
        w = QtWidgets.QWidget(parent)
        tx = QtWidgets.QCheckBox("x", w)
        ty = QtWidgets.QCheckBox("y", w)
        tz = QtWidgets.QCheckBox("z", w)
        rot = QtWidgets.QCheckBox("R", w)

        tx.toggled.connect(lambda _c: self.commitData.emit(w))
        ty.toggled.connect(lambda _c: self.commitData.emit(w))
        tz.toggled.connect(lambda _c: self.commitData.emit(w))
        rot.toggled.connect(lambda _c: self.commitData.emit(w))

        lay = QtWidgets.QHBoxLayout(w)
        lay.setContentsMargins(4, 0, 4, 0)
        lay.setSpacing(6)
        lay.addWidget(tx)
        lay.addWidget(ty)
        lay.addWidget(tz)
        lay.addWidget(rot)
        return w

    def setEditorData(self, editor, index):
        mask = int(index.model().data(index, QtCore.Qt.EditRole) or 0)
        for i in range(editor.layout().count()):
            cb = editor.layout().itemAt(i).widget()
            blocker = QtCore.QSignalBlocker(cb)
            if i == 0:  # Translation X (Bit 0)
                cb.setChecked(bool(mask & 1))
            elif i == 1:  # Translation Y (Bit 1)
                cb.setChecked(bool(mask & 2))
            elif i == 2:  # Translation Z (Bit 2)
                cb.setChecked(bool(mask & 4))
            elif i == 3:  # Rotation (Bit 3)
                cb.setChecked(bool(mask & 8))

    def setModelData(self, editor, model, index):
        mask = 0
        for i in range(editor.layout().count()):
            cb = editor.layout().itemAt(i).widget()
            if i == 0 and cb.isChecked():
                mask |= 1
            elif i == 1 and cb.isChecked():
                mask |= 2
            elif i == 2 and cb.isChecked():
                mask |= 4
            elif i == 3 and cb.isChecked():
                mask |= 8
        model.setData(index, mask, QtCore.Qt.EditRole)

    def updateEditorGeometry(self, editor, option, index):
        editor.setGeometry(option.rect)


class SensorPoseTableModel(MyTableModel):
    def __init__(self, parent=None, *args):
        super(SensorPoseTableModel, self).__init__()
        self.poses = []
        self.original_poses = []
        self.poses_in_vehicle_coordinate_system = []
        self.show_vehicle_coordinates = True
        self.header_labels = [
            "from", "to", "Translation (in m)", "Euler rotation (in deg.)", "Quat. rotation", "Distance (in m)",
            "Optimize"
        ]
        self.optimize_bits = {}
        self.utm_origin = None
        self.optimize_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/sensor_poses_to_optimize',
                                            OptimizeSensorPoses,
                                            queue_size=1)

    def setUtmOrigin(self, msg):
        self.beginResetModel()
        self.utm_origin = msg
        self.endResetModel()
        self.layoutChanged.emit()

    def update(self, msg):
        if QApplication.mouseButtons() == QtCore.Qt.NoButton:
            self.beginResetModel()
            self.original_poses = list(msg.poses)
            self.poses = list(msg.poses)
            self.poses_in_vehicle_coordinate_system = list(getattr(msg, "poses_in_vehicle_coordinate_system", []))
            if self.show_vehicle_coordinates and len(self.poses_in_vehicle_coordinate_system) == len(self.poses):
                self.poses = self.poses_in_vehicle_coordinate_system
            self.endResetModel()

            self.layoutChanged.emit()

    def setShowVehicleCoordinates(self, show_vehicle_coordinates: bool):
        if self.show_vehicle_coordinates == show_vehicle_coordinates:
            return

        self.beginResetModel()
        self.show_vehicle_coordinates = show_vehicle_coordinates
        if self.show_vehicle_coordinates and len(self.poses_in_vehicle_coordinate_system) == len(self.original_poses):
            self.poses = list(self.poses_in_vehicle_coordinate_system)
        else:
            self.poses = list(self.original_poses)
        self.endResetModel()

        self.layoutChanged.emit()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.poses)

    def ensure_default_mask(self, mask):
        return mask if mask is not None else (1 | 2 | 4 | 8)

    def setData(self, index, value, role):
        if not index.isValid():
            return False

        if role == QtCore.Qt.EditRole and index.column() == 6:
            row = index.row()
            pose = self.poses[row]

            mask = int(value)

            self.optimize_bits[(pose.header.frame_id, pose.child_frame_id)] = mask

            msg = OptimizeSensorPoses()
            for p in self.poses:
                p_msg = OptimizeSensorPose()
                p_msg.from_frame = p.header.frame_id
                p_msg.to_frame = p.child_frame_id

                if (p.header.frame_id, p.child_frame_id) not in self.optimize_bits:
                    self.optimize_bits[(p.header.frame_id, p.child_frame_id)] = (1 | 2 | 4 | 8)

                p_msg.optimize_translation_x = bool(self.optimize_bits[(p.header.frame_id, p.child_frame_id)] & 1)
                p_msg.optimize_translation_y = bool(self.optimize_bits[(p.header.frame_id, p.child_frame_id)] & 2)
                p_msg.optimize_translation_z = bool(self.optimize_bits[(p.header.frame_id, p.child_frame_id)] & 4)
                p_msg.optimize_rotation = bool(self.optimize_bits[(p.header.frame_id, p.child_frame_id)] & 8)
                msg.optimize_sensor_poses.append(p_msg)
            self.optimize_pub.publish(msg)

        return MyTableModel.setData(self, index, value, role)

    def data(self, index, role=QtCore.Qt.DisplayRole):
        col = index.column()
        row = index.row()

        pose = self.poses[row]

        if role == QtCore.Qt.DisplayRole:
            t = pose.transform.translation
            q = pose.transform.rotation

            euler = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz', degrees=True)

            if col == 0:
                origin = self.utm_origin
                if (origin is not None and not self.show_vehicle_coordinates
                        and pose.header.frame_id == origin.header.frame_id):
                    return "utm"
                return pose.header.frame_id
            elif col == 1:
                return pose.child_frame_id
            elif col == 2:
                origin = self.utm_origin
                if (origin is not None and not self.show_vehicle_coordinates
                        and pose.header.frame_id == origin.header.frame_id):
                    return "E: %.3f, N: %.3f, alt: %.3f" % (
                        origin.easting + t.x, origin.northing + t.y, origin.altitude + t.z)
                return "x: %.3f, y: %.3f, z: %.3f" % (t.x, t.y, t.z)
            elif col == 3:
                return "r: %.3f, p: %.3f, y: %.3f" % (euler[0], euler[1], euler[2])
            elif col == 4:
                return "x: %.3f, y: %.3f, z: %.3f, w: %.3f" % (q.x, q.y, q.z, q.w)
            elif col == 5:
                origin = self.utm_origin
                if (origin is not None and not self.show_vehicle_coordinates
                        and pose.header.frame_id == origin.header.frame_id):
                    return ""
                return "%.3f" % math.sqrt(t.x ** 2 + t.y ** 2 + t.z ** 2)

        if role == QtCore.Qt.EditRole and col == 6:
            mask = self.ensure_default_mask(self.optimize_bits.get((pose.header.frame_id, pose.child_frame_id)))
            return mask

        #  Fallback
        return QtCore.QVariant()

    def flags(self, index):
        col = index.column()
        if col == 6:
            return QtCore.Qt.ItemIsEditable | MyTableModel.flags(self, index)
        else:
            return MyTableModel.flags(self, index)


class BoardPoseTableModel(MyTableModel):
    def __init__(self, parent=None, *args):
        super(BoardPoseTableModel, self).__init__()
        self.poses = []
        self.header_labels = [
            "from", "to", "Translation (in m)", "Euler rotation (in deg.)", "Quat. rotation", "Distance (in m)",
            "Optimize"
        ]
        self.optimize = {}
        self.optimize_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/sensor_poses_to_optimize',
                                            OptimizeSensorPoses,
                                            queue_size=1)

    def update(self, msg):
        if QApplication.mouseButtons() == QtCore.Qt.NoButton:
            self.beginResetModel()
            self.poses = msg.poses
            self.endResetModel()

            self.layoutChanged.emit()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.poses)

    def setData(self, index, value, role):
        if not index.isValid():
            return False

        if role == QtCore.Qt.CheckStateRole:
            row = index.row()
            pose = self.poses[row]

            self.beginResetModel()
            self.optimize[(pose.header.frame_id, pose.child_frame_id)] = value == QtCore.Qt.Checked
            self.endResetModel()

            self.layoutChanged.emit()

            msg = OptimizeSensorPoses()
            for p in self.poses:
                p_msg = OptimizeSensorPose()
                p_msg.from_frame = p.header.frame_id
                p_msg.to_frame = p.child_frame_id

                if (p.header.frame_id, p.child_frame_id) not in self.optimize:
                    self.optimize[(p.header.frame_id, p.child_frame_id)] = True

                optimize = self.optimize[(p.header.frame_id, p.child_frame_id)]
                p_msg.optimize_translation_x = optimize
                p_msg.optimize_translation_y = optimize
                p_msg.optimize_translation_z = optimize
                p_msg.optimize_rotation = optimize
                msg.optimize_sensor_poses.append(p_msg)
            self.optimize_pub.publish(msg)

        return MyTableModel.setData(self, index, value, role)

    def data(self, index, role=QtCore.Qt.DisplayRole):
        col = index.column()
        row = index.row()

        if role == QtCore.Qt.DisplayRole:
            pose = self.poses[row]
            t = pose.transform.translation
            q = pose.transform.rotation

            euler = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz', degrees=True)

            if col == 0:
                return pose.header.frame_id
            elif col == 1:
                return pose.child_frame_id
            elif col == 2:
                return "x: %.3f, y: %.3f, z: %.3f" % (t.x, t.y, t.z)
            elif col == 3:
                return "r: %.3f, p: %.3f, y: %.3f" % (euler[0], euler[1], euler[2])
            elif col == 4:
                return "x: %.3f, y: %.3f, z: %.3f, w: %.3f" % (q.x, q.y, q.z, q.w)
            elif col == 5:
                return "%.3f" % math.sqrt(t.x ** 2 + t.y ** 2 + t.z ** 2)

        if role == QtCore.Qt.CheckStateRole:
            if col == 6:
                pose = self.poses[row]
                if not (pose.header.frame_id, pose.child_frame_id) in self.optimize:
                    self.optimize[(pose.header.frame_id, pose.child_frame_id)] = True
                if self.optimize[(pose.header.frame_id, pose.child_frame_id)]:
                    return QtCore.Qt.Checked
                else:
                    return QtCore.Qt.Unchecked

        #  Fallback
        return QtCore.QVariant()

    def flags(self, index):
        col = index.column()
        if col == 6:
            return QtCore.Qt.ItemIsUserCheckable | MyTableModel.flags(self, index)
        else:
            return MyTableModel.flags(self, index)


class DetectionStatusTableModel(MyTableModel):
    # Age threshold (s) above which a measurement is shown red; mirrored from the
    # calibration node's max_measurement_age parameter (see timeoutCallback).
    max_measurement_age = 2.0

    def __init__(self, parent=None, *args):
        super(DetectionStatusTableModel, self).__init__()
        self.detection_status = []
        self.header_labels = [
            "Sensor", "Num. Detections", "Age (in s)"
        ]

    def update(self, msg):
        if QApplication.mouseButtons() == QtCore.Qt.NoButton:
            self.beginResetModel()
            self.detection_status = msg.detection_stati
            self.endResetModel()

            self.layoutChanged.emit()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.detection_status)

    def data(self, index, role=QtCore.Qt.DisplayRole):
        col = index.column()
        row = index.row()

        detection_status = self.detection_status[row]

        if role == QtCore.Qt.DisplayRole:
            if col == 0:
                return detection_status.header.frame_id
            elif col == 1:
                return detection_status.num_detections
            elif col == 2:
                return "%.2f" % (now_sec() - stamp_to_sec(detection_status.header.stamp))

        if role == QtCore.Qt.BackgroundRole:
            if col == 1:
                if detection_status.num_detections > 0:
                    return QtGui.QColor('#00FF00')
                else:
                    return QtGui.QColor('#FF0000')
            elif col == 2:
                if (now_sec() - stamp_to_sec(detection_status.header.stamp)) < self.max_measurement_age:
                    return QtGui.QColor('#00FF00')
                else:
                    return QtGui.QColor('#FF0000')

        #  Fallback
        return QtCore.QVariant()


LIDAR_STATUS_TOPIC_RE = re.compile(r"hole_pattern_detector_([^/]+)/detection_status$")


class ExtrinsicSensorCalib(Plugin):
    slider_factor = 1000.0

    def __init__(self, context):
        super(ExtrinsicSensorCalib, self).__init__(context)
        self.setObjectName('ExtrinsicSensorCalib')

        self._disp = Dispatcher()

        self._widget = QWidget()
        pkg_path = get_package_path('rqt_sensor_calib')
        ui_file = os.path.join(pkg_path, 'resource', 'ExtrinsicSensorCalib.ui')
        uic.loadUi(ui_file, self._widget)
        self._widget.setObjectName('ExtrinsicSensorCalibUi')
        if context.serial_number() > 1:
            self._widget.setWindowTitle(self._widget.windowTitle() + (' (%d)' % context.serial_number()))
        context.add_widget(self._widget)

        self.residuals_model = ResidualsTableModelWithCheckbox()
        residuals_sorter_model = QtCore.QSortFilterProxyModel()
        residuals_sorter_model.setSourceModel(self.residuals_model)
        residuals_sorter_model.setSortRole(QtCore.Qt.EditRole)
        self._widget.residuals_table_view.setModel(residuals_sorter_model)
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents)  # Sensor
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(1,
                                                                                  QHeaderView.ResizeToContents)  # Board
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(2,
                                                                                  QHeaderView.ResizeToContents)  # Unit
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(3, QHeaderView.Stretch)  # RMSE
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(4, QHeaderView.Stretch)  # Min.
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(5, QHeaderView.Stretch)  # Max.
        self._widget.residuals_table_view.horizontalHeader().setSectionResizeMode(6, QHeaderView.Stretch)  # Count

        self.overall_residuals_model = ResidualsTableModel()
        overall_residuals_sorter_model = QtCore.QSortFilterProxyModel()
        overall_residuals_sorter_model.setSourceModel(self.overall_residuals_model)
        overall_residuals_sorter_model.setSortRole(QtCore.Qt.EditRole)
        self._widget.overall_residuals_table_view.setModel(overall_residuals_sorter_model)
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents)  # Sensor
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(
            1, QHeaderView.ResizeToContents)  # Board
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(
            2, QHeaderView.ResizeToContents)  # Unit
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(3,
                                                                                          QHeaderView.Stretch)  # RMSE
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(4,
                                                                                          QHeaderView.Stretch)  # Min.
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(5,
                                                                                          QHeaderView.Stretch)  # Max.
        self._widget.overall_residuals_table_view.horizontalHeader().setSectionResizeMode(6,
                                                                                          QHeaderView.Stretch)  # Count

        self.sensor_poses_model = SensorPoseTableModel()
        self._widget.sensor_poses_table_view.setModel(self.sensor_poses_model)
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents)  # from
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(1,
                                                                                     QHeaderView.ResizeToContents)  # to
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(
            2, QHeaderView.ResizeToContents)  # translation
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(
            3, QHeaderView.ResizeToContents)  # rotation
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(4,
                                                                                     QHeaderView.Stretch)  # quaternion
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(5,
                                                                                     QHeaderView.Stretch)  # distance
        self._widget.sensor_poses_table_view.setColumnWidth(5, 45)
        self._widget.sensor_poses_table_view.horizontalHeader().setSectionResizeMode(6,
                                                                                     QHeaderView.ResizeToContents)  # optimize
        self._widget.sensor_poses_table_view.setColumnHidden(4, True)  # hide quaternion display

        delegate = OptimizePoseDelegate(self._widget.sensor_poses_table_view)
        self._widget.sensor_poses_table_view.setItemDelegateForColumn(6, delegate)
        for r in range(self.sensor_poses_model.rowCount()):
            self._widget.sensor_poses_table_view.openPersistentEditor(self.sensor_poses_model.index(r, 6))

        def _open_all():
            for r in range(self.sensor_poses_model.rowCount()):
                self._widget.sensor_poses_table_view.openPersistentEditor(self.sensor_poses_model.index(r, 6))

        self.sensor_poses_model.rowsInserted.connect(lambda _p, _f, _l: _open_all())
        self.sensor_poses_model.modelReset.connect(_open_all)
        self.sensor_poses_model.layoutChanged.connect(_open_all)

        self.board_poses_model = BoardPoseTableModel()
        self._widget.board_poses_table_view.setModel(self.board_poses_model)
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents)  # from
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(1,
                                                                                    QHeaderView.ResizeToContents)  # to
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(
            2, QHeaderView.ResizeToContents)  # translation
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(
            3, QHeaderView.ResizeToContents)  # rotation
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(4,
                                                                                    QHeaderView.Stretch)  # quaternion
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(5,
                                                                                    QHeaderView.Stretch)  # distance
        self._widget.board_poses_table_view.setColumnWidth(5, 45)
        self._widget.board_poses_table_view.horizontalHeader().setSectionResizeMode(6,
                                                                                    QHeaderView.ResizeToContents)  # optimize
        self._widget.board_poses_table_view.setColumnHidden(4, True)  # hide quaternion display

        self.reset_only_selected_components = False
        self.copy_use_quaternions = True
        self.copy_use_degrees = True
        self.copy_use_vehicle_coordinates = False
        self.utm_view_default_applied = False
        self.copy_use_inverse_pose = False

        self._widget.sensor_poses_table_view.setContextMenuPolicy(QtCore.Qt.CustomContextMenu)
        self._widget.sensor_poses_table_view.customContextMenuRequested.connect(self._showSensorPosesContextMenu)
        self.show_pose_action = QAction("Show full pose", self)
        self.show_pose_action.setCheckable(True)
        self.show_pose_action.setChecked(False)
        self.show_pose_action.triggered.connect(self._showPose)

        self.show_pose_vehicle_action = QAction("Show pose in vehicle coordinate axes convention (ISO 8855)", self)
        self.show_pose_vehicle_action.setCheckable(True)
        self.show_pose_vehicle_action.setChecked(True)
        self.show_pose_vehicle_action.triggered.connect(self._showPoseInVehicleCoordinates)

        self.show_pose_action_group = QtWidgets.QActionGroup(self)
        self.show_pose_action_group.setExclusive(True)
        self.show_pose_action_group.addAction(self.show_pose_action)
        self.show_pose_action_group.addAction(self.show_pose_vehicle_action)

        self.copy_use_quaternions_action = QAction("Use Quaternions", self)
        self.copy_use_quaternions_action.setCheckable(True)
        self.copy_use_quaternions_action.setChecked(True)
        self.copy_use_quaternions_action.triggered.connect(self._setCopyModeQuaternions)

        self.copy_use_euler_action = QAction("Use Euler angles", self)
        self.copy_use_euler_action.setCheckable(True)
        self.copy_use_euler_action.setChecked(False)
        self.copy_use_euler_action.triggered.connect(self._setCopyModeEuler)

        self.copy_mode_action_group = QtWidgets.QActionGroup(self)
        self.copy_mode_action_group.setExclusive(True)
        self.copy_mode_action_group.addAction(self.copy_use_quaternions_action)
        self.copy_mode_action_group.addAction(self.copy_use_euler_action)

        self.copy_use_degrees_action = QAction("Degrees", self)
        self.copy_use_degrees_action.setCheckable(True)
        self.copy_use_degrees_action.setChecked(True)
        self.copy_use_degrees_action.setEnabled(False)
        self.copy_use_degrees_action.triggered.connect(self._setCopyUnitDegrees)

        self.copy_use_radians_action = QAction("Radians", self)
        self.copy_use_radians_action.setCheckable(True)
        self.copy_use_radians_action.setChecked(False)
        self.copy_use_radians_action.setEnabled(False)
        self.copy_use_radians_action.triggered.connect(self._setCopyUnitRadians)

        self.copy_unit_action_group = QtWidgets.QActionGroup(self)
        self.copy_unit_action_group.setExclusive(True)
        self.copy_unit_action_group.addAction(self.copy_use_degrees_action)
        self.copy_unit_action_group.addAction(self.copy_use_radians_action)

        self.copy_use_vehicle_coordinates_action = QAction("Use vehicle coordinates", self)
        self.copy_use_vehicle_coordinates_action.setCheckable(True)
        self.copy_use_vehicle_coordinates_action.setChecked(False)
        self.copy_use_vehicle_coordinates_action.triggered.connect(self._toggleCopyVehicleCoordinates)

        self.copy_use_inverse_pose_action = QAction("Use inverse pose", self)
        self.copy_use_inverse_pose_action.setCheckable(True)
        self.copy_use_inverse_pose_action.setChecked(False)
        self.copy_use_inverse_pose_action.triggered.connect(self._toggleCopyInversePose)

        self.copy_sensor_pose_action = QAction("Copy", self)
        self.copy_sensor_pose_action.triggered.connect(self.copySensorPoseToClipboard)

        self.reset_full_pose_action = QAction("Reset full pose", self)
        self.reset_full_pose_action.setCheckable(True)
        self.reset_full_pose_action.setChecked(True)
        self.reset_full_pose_action.triggered.connect(self._setResetModeFullPose)

        self.reset_selected_components_action = QAction("Reset only selected components", self)
        self.reset_selected_components_action.setCheckable(True)
        self.reset_selected_components_action.setChecked(False)
        self.reset_selected_components_action.triggered.connect(self._setResetModeSelectedComponents)

        self.reset_mode_action_group = QtWidgets.QActionGroup(self)
        self.reset_mode_action_group.setExclusive(True)
        self.reset_mode_action_group.addAction(self.reset_full_pose_action)
        self.reset_mode_action_group.addAction(self.reset_selected_components_action)

        self.reset_sensor_pose_initial_tf_action = QAction("Reset sensor pose from initial tf", self)
        self.reset_sensor_pose_initial_tf_action.triggered.connect(self.resetSensorPoseFromInitialTF)
        self.reset_sensor_pose_current_tf_action = QAction("Reset sensor pose from current tf", self)
        self.reset_sensor_pose_current_tf_action.triggered.connect(self.resetSensorPoseFromCurrentTF)
        self.reset_sensor_pose_zero_action = QAction("Reset sensor pose to zero", self)
        self.reset_sensor_pose_zero_action.triggered.connect(self.resetSensorPoseToZero)
        self._widget.board_poses_table_view.setContextMenuPolicy(QtCore.Qt.ActionsContextMenu)
        reset_board_pose_action = QAction("Reset board pose", self)
        reset_board_pose_action.triggered.connect(self.resetBoardPose)
        self._widget.board_poses_table_view.addAction(reset_board_pose_action)

        self.detection_status_model = DetectionStatusTableModel()
        self._widget.detection_status_table_view.setModel(self.detection_status_model)
        self._widget.detection_status_table_view.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents)  # Sensor
        self._widget.detection_status_table_view.horizontalHeader().setSectionResizeMode(1,
                                                                                         QHeaderView.ResizeToContents)  # Num
        self._widget.detection_status_table_view.horizontalHeader().setSectionResizeMode(2,
                                                                                         QHeaderView.ResizeToContents)  # Age

        self.lidar_statuses = {}
        self.lidar_status_subs = {}

        self._widget.measurement_idx_combo_box.currentIndexChanged.connect(self._onMeasurementComboChanged)
        self.last_published_measurement = None

        self._disp.residuals_msg.connect(self.residuals_model.update, QtCore.Qt.QueuedConnection)
        self._disp.overall_residuals_msg.connect(self.overall_residuals_model.update, QtCore.Qt.QueuedConnection)
        self._disp.board_poses_msg.connect(self.board_poses_model.update, QtCore.Qt.QueuedConnection)
        self._disp.sensor_poses_msg.connect(self.sensor_poses_model.update, QtCore.Qt.QueuedConnection)
        self._disp.detection_status_msg.connect(self.detection_status_model.update, QtCore.Qt.QueuedConnection)
        self._disp.measurement_indices_msg.connect(self._updateMeasurementCombo, QtCore.Qt.QueuedConnection)
        self._disp.lidar_status_msg.connect(self._updateLidarStatus, QtCore.Qt.QueuedConnection)
        self._disp.utm_origin_msg.connect(self.sensor_poses_model.setUtmOrigin, QtCore.Qt.QueuedConnection)
        self._disp.utm_origin_msg.connect(self._applyUtmViewDefault, QtCore.Qt.QueuedConnection)

        self.subs = []
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/residuals",
                                          Residuals, lambda m: self._disp.residuals_msg.emit(m), latched=True))
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/overall_residuals",
                                          Residuals, lambda m: self._disp.overall_residuals_msg.emit(m), latched=True))
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/status",
                                          String, self._statusCallback, latched=True))
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/board_poses",
                                          EstimatedPoses, lambda m: self._disp.board_poses_msg.emit(m), latched=True))
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/sensor_poses",
                                          EstimatedPoses, lambda m: self._disp.sensor_poses_msg.emit(m), latched=True))
        self.subs.append(create_subscriber("/sensor_calib/absolute_gnss_measurement/origin",
                                          UtmPoint, lambda m: self._disp.utm_origin_msg.emit(m), latched=True))
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/detection_status",
                                          DetectionStati, lambda m: self._disp.detection_status_msg.emit(m), latched=True))
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/measurement_indices",
                                          MeasurementIndices, lambda m: self._disp.measurement_indices_msg.emit(m), latched=True))

        self.measure_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/measure', Bool, queue_size=1)
        self.remove_last_measurement_pub = create_publisher(
            '/sensor_calib/extrinsic_sensor_calib/requests/remove_last_measurement', Empty, queue_size=1)

        self.solve_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/solve', Empty, queue_size=1)
        self.verify_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/verify', Empty, queue_size=1)

        self.reset_sensor_pose_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/reset_sensor_pose',
                                                     Reset,
                                                     queue_size=1)
        self.reset_board_pose_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/reset_board_pose',
                                                    Reset,
                                                    queue_size=1)

        self.preview_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/preview', Bool, queue_size=1)

        self.save_to_file_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/save_to_file',
                                                String,
                                                queue_size=1)
        self.load_from_file_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/load_from_file',
                                                  String,
                                                  queue_size=1)

        self.measurement_idx_pub = create_publisher(
            '/sensor_calib/extrinsic_sensor_calib/requests/measurement_idx_to_visualize', MeasurementIndex,
            queue_size=1)

        self._widget.measure_button.clicked.connect(self._measureButtonClicked)
        self._widget.amend_button.clicked.connect(self._amendButtonClicked)
        self._widget.remove_last_measurement_button.clicked.connect(self._removeLastMeasurementButtonClicked)

        self._widget.solve_button.clicked.connect(self._solveButtonClicked)
        self._widget.verify_button.clicked.connect(self._verifyButtonClicked)

        self._widget.reset_button.clicked.connect(self._resetButtonClicked)
        self._widget.preview_button.toggled.connect(self._previewButtonToggled)

        self._widget.save_to_file_button.clicked.connect(self._saveToFileButtonClicked)
        self._widget.load_from_file_button.clicked.connect(self._loadFromFileButtonClicked)

        self.file_dialog = QFileDialog(directory=QtCore.QDir.homePath())

        self.last_status_update_time = datetime.min

        self.timeout_timer = QtCore.QTimer(self)
        self.timeout_timer.timeout.connect(self.timeoutCallback)
        self.timeout_timer.start(100)

    def shutdown_plugin(self):
        try:
            self.timeout_timer.stop()
        except Exception:
            pass
        try:
            for s in getattr(self, "subs", []):
                try:
                    s.unregister()
                except Exception:
                    pass
        except Exception:
            pass
        for pub in ["measure_pub", "remove_last_measurement_pub", "solve_pub", "verify_pub",
                    "reset_sensor_pose_pub", "reset_board_pose_pub", "preview_pub",
                    "save_to_file_pub", "load_from_file_pub", "measurement_idx_pub"]:
            p = getattr(self, pub, None)
            try:
                p.unregister()
            except Exception:
                pass

    def timeoutCallback(self):
        age = datetime.now() - self.last_status_update_time
        if age.total_seconds() > 2.0:
            self._widget.status_label.setText("No connection to extrinsic_sensor_calib node!")
        # Refresh the age threshold from the node every ~3 s (timer fires at 100 ms).
        self._age_param_counter = getattr(self, "_age_param_counter", 0) + 1
        if self._age_param_counter >= 30:
            self._age_param_counter = 0
            DetectionStatusTableModel.max_measurement_age = get_remote_parameter(
                "/sensor_calib/extrinsic_sensor_calib", "max_measurement_age",
                DetectionStatusTableModel.max_measurement_age)
            self._discoverLidarStatusTopics()

    def _discoverLidarStatusTopics(self):
        for topic in get_topic_names():
            match = LIDAR_STATUS_TOPIC_RE.search(topic)
            if match is None or match.group(1) in self.lidar_status_subs:
                continue
            lidar = match.group(1)
            self.lidar_status_subs[lidar] = create_subscriber(
                topic, String,
                lambda m, lidar=lidar: self._disp.lidar_status_msg.emit(lidar, m.data))
            self.subs.append(self.lidar_status_subs[lidar])
            if lidar not in self.lidar_statuses:
                self.lidar_statuses[lidar] = "no detector status yet"
            self._renderLidarStatuses()

    def _updateLidarStatus(self, lidar, text):
        self.lidar_statuses[lidar] = text
        self._renderLidarStatuses()

    def _renderLidarStatuses(self):
        lines = []
        for lidar in sorted(self.lidar_statuses):
            text = self.lidar_statuses[lidar]
            style = " style='color:#e6a700'" if "too wide" in text else ""
            lines.append("<b>%s:</b> <span%s>%s</span>" % (
                html.escape(lidar), style, html.escape(text)))
        self._widget.lidar_status_label.setText("<br/>".join(lines))

    def copySensorPoseToClipboard(self):
        selected_indices = self._widget.sensor_poses_table_view.selectionModel().selectedRows()
        if len(selected_indices) > 0:
            row = selected_indices[0].row()
            if self.copy_use_vehicle_coordinates:
                if row >= len(self.sensor_poses_model.poses_in_vehicle_coordinate_system):
                    return
                pose = self.sensor_poses_model.poses_in_vehicle_coordinate_system[row]
            else:
                if row >= len(self.sensor_poses_model.original_poses):
                    return
                pose = self.sensor_poses_model.original_poses[row]

            t = pose.transform.translation
            q = pose.transform.rotation
            t_x, t_y, t_z = t.x, t.y, t.z
            origin = self.sensor_poses_model.utm_origin
            if (not self.copy_use_vehicle_coordinates and origin is not None
                    and pose.header.frame_id == origin.header.frame_id):
                t_x, t_y, t_z = origin.easting + t_x, origin.northing + t_y, origin.altitude + t_z

            if self.copy_use_inverse_pose:
                r_inv = Rotation.from_quat([q.x, q.y, q.z, q.w]).inv()
                t_inv = -r_inv.apply([t_x, t_y, t_z])
                q_inv = r_inv.as_quat()
                t_x, t_y, t_z = t_inv[0], t_inv[1], t_inv[2]
                q_x, q_y, q_z, q_w = q_inv[0], q_inv[1], q_inv[2], q_inv[3]
            else:
                q_x, q_y, q_z, q_w = q.x, q.y, q.z, q.w

            if self.copy_use_quaternions:
                pose_str = "pose: {{x: {0:.6f}, y: {1:.6f}, z: {2:.6f}, q_x: {3:.16f}, q_y: {4:.16f}, q_z: {5:.16f}, q_w: {6:.16f}}}".format(
                    t_x, t_y, t_z, q_x, q_y, q_z, q_w)
            else:
                euler = Rotation.from_quat([q_x, q_y, q_z, q_w]).as_euler('xyz', degrees=self.copy_use_degrees)
                pose_str = "pose: {{x: {0:.6f}, y: {1:.6f}, z: {2:.6f}, roll: {3:.16f}, pitch: {4:.16f}, yaw: {5:.16f}}}".format(
                    t_x, t_y, t_z, euler[0], euler[1], euler[2])

            clipboard = QApplication.clipboard()
            clipboard.setText(pose_str)

    def _makeSeparatorAction(self):
        separator = QAction(self._widget.sensor_poses_table_view)
        separator.setSeparator(True)
        return separator

    def _setCopyModeQuaternions(self):
        self.copy_use_quaternions = True
        self.copy_use_quaternions_action.setChecked(True)
        self.copy_use_euler_action.setChecked(False)
        self.copy_use_degrees_action.setEnabled(False)
        self.copy_use_radians_action.setEnabled(False)

    def _setCopyModeEuler(self):
        self.copy_use_quaternions = False
        self.copy_use_quaternions_action.setChecked(False)
        self.copy_use_euler_action.setChecked(True)
        self.copy_use_degrees_action.setEnabled(True)
        self.copy_use_radians_action.setEnabled(True)

    def _setCopyUnitDegrees(self):
        self.copy_use_degrees = True
        self.copy_use_degrees_action.setChecked(True)
        self.copy_use_radians_action.setChecked(False)

    def _setCopyUnitRadians(self):
        self.copy_use_degrees = False
        self.copy_use_degrees_action.setChecked(False)
        self.copy_use_radians_action.setChecked(True)

    def _toggleCopyVehicleCoordinates(self):
        self.copy_use_vehicle_coordinates = self.copy_use_vehicle_coordinates_action.isChecked()

    def _toggleCopyInversePose(self):
        self.copy_use_inverse_pose = self.copy_use_inverse_pose_action.isChecked()

    def _setResetModeFullPose(self):
        self.reset_only_selected_components = False
        self.reset_full_pose_action.setChecked(True)
        self.reset_selected_components_action.setChecked(False)

    def _setResetModeSelectedComponents(self):
        self.reset_only_selected_components = True
        self.reset_full_pose_action.setChecked(False)
        self.reset_selected_components_action.setChecked(True)

    def _showSensorPosesContextMenu(self, pos):
        menu = QtWidgets.QMenu(self._widget.sensor_poses_table_view)

        menu.addAction(self.show_pose_action)
        menu.addAction(self.show_pose_vehicle_action)
        menu.addSeparator()

        copy_submenu = menu.addMenu("Copy sensor pose")
        copy_submenu.addAction(self.copy_sensor_pose_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_use_quaternions_action)
        copy_submenu.addAction(self.copy_use_euler_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_use_degrees_action)
        copy_submenu.addAction(self.copy_use_radians_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_use_vehicle_coordinates_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_use_inverse_pose_action)

        menu.addSeparator()

        reset_submenu = menu.addMenu("Reset sensor pose")
        reset_submenu.addAction(self.reset_sensor_pose_initial_tf_action)
        reset_submenu.addAction(self.reset_sensor_pose_current_tf_action)
        reset_submenu.addAction(self.reset_sensor_pose_zero_action)
        reset_submenu.addSeparator()
        reset_submenu.addAction(self.reset_full_pose_action)
        reset_submenu.addAction(self.reset_selected_components_action)

        menu.exec_(self._widget.sensor_poses_table_view.viewport().mapToGlobal(pos))

    def _publishResetSensorPose(self, msg):
        if self.reset_only_selected_components:
            selected_indices = self._widget.sensor_poses_table_view.selectionModel().selectedRows()
            if len(selected_indices) > 0:
                row = selected_indices[0].row()
                if row < len(self.sensor_poses_model.poses):
                    pose = self.sensor_poses_model.poses[row]
                    mask = self.sensor_poses_model.optimize_bits.get(
                        (pose.header.frame_id, pose.child_frame_id), (1 | 2 | 4 | 8))
                    msg.reset_translation_x = bool(mask & 1)
                    msg.reset_translation_y = bool(mask & 2)
                    msg.reset_translation_z = bool(mask & 4)
                    msg.reset_rotation = bool(mask & 8)
                else:
                    msg.reset_translation_x = True
                    msg.reset_translation_y = True
                    msg.reset_translation_z = True
                    msg.reset_rotation = True
            else:
                msg.reset_translation_x = True
                msg.reset_translation_y = True
                msg.reset_translation_z = True
                msg.reset_rotation = True
        else:
            msg.reset_translation_x = True
            msg.reset_translation_y = True
            msg.reset_translation_z = True
            msg.reset_rotation = True
        self.reset_sensor_pose_pub.publish(msg)

    def _applyUtmViewDefault(self, _msg):
        if not self.utm_view_default_applied:
            self.utm_view_default_applied = True
            self._showPose()

    def _showPose(self):
        self.show_pose_action.setChecked(True)
        self.show_pose_vehicle_action.setChecked(False)
        self.sensor_poses_model.setShowVehicleCoordinates(False)

    def _showPoseInVehicleCoordinates(self):
        self.show_pose_action.setChecked(False)
        self.show_pose_vehicle_action.setChecked(True)
        self.sensor_poses_model.setShowVehicleCoordinates(True)

    def resetSensorPoseFromInitialTF(self):
        selected_indices = self._widget.sensor_poses_table_view.selectionModel().selectedRows()
        if len(selected_indices) > 0:
            pose = self.sensor_poses_model.poses[selected_indices[0].row()]
            msg = Reset()
            msg.from_frame_id = pose.header.frame_id
            msg.to_frame_id = pose.child_frame_id
            msg.mode = Reset.MODE_INITIAL_TF
            self._publishResetSensorPose(msg)

    def resetSensorPoseFromCurrentTF(self):
        selected_indices = self._widget.sensor_poses_table_view.selectionModel().selectedRows()
        if len(selected_indices) > 0:
            pose = self.sensor_poses_model.poses[selected_indices[0].row()]
            msg = Reset()
            msg.from_frame_id = pose.header.frame_id
            msg.to_frame_id = pose.child_frame_id
            msg.mode = Reset.MODE_CURRENT_TF
            self._publishResetSensorPose(msg)

    def resetSensorPoseToZero(self):
        selected_indices = self._widget.sensor_poses_table_view.selectionModel().selectedRows()
        if len(selected_indices) > 0:
            pose = self.sensor_poses_model.poses[selected_indices[0].row()]
            msg = Reset()
            msg.from_frame_id = pose.header.frame_id
            msg.to_frame_id = pose.child_frame_id
            msg.mode = Reset.MODE_ZERO
            self._publishResetSensorPose(msg)

    def resetBoardPose(self):
        selected_indices = self._widget.board_poses_table_view.selectionModel().selectedRows()
        if len(selected_indices) > 0:
            pose = self.board_poses_model.poses[selected_indices[0].row()]
            msg = Reset()
            msg.from_frame_id = pose.header.frame_id
            msg.to_frame_id = pose.child_frame_id
            msg.mode = Reset.MODE_INITIAL_TF
            self.reset_board_pose_pub.publish(msg)

    def _measureButtonClicked(self):
        msg = Bool()
        msg.data = True
        self.measure_pub.publish(msg)

    def _amendButtonClicked(self):
        msg = Bool()
        msg.data = False
        self.measure_pub.publish(msg)

    def _removeLastMeasurementButtonClicked(self):
        self.remove_last_measurement_pub.publish(Empty())

    def _solveButtonClicked(self):
        self.solve_pub.publish(Empty())

    def _verifyButtonClicked(self):
        self.verify_pub.publish(Empty())

    def _resetButtonClicked(self):
        msg = Reset()
        msg.from_frame_id = ''
        msg.to_frame_id = ''
        msg.mode = Reset.MODE_INITIAL_TF
        msg.reset_translation_x = True
        msg.reset_translation_y = True
        msg.reset_translation_z = True
        msg.reset_rotation = True
        self.reset_sensor_pose_pub.publish(msg)
        self.reset_board_pose_pub.publish(msg)

    def _previewButtonToggled(self, checked):
        msg = Bool()
        msg.data = checked
        self.preview_pub.publish(msg)

    def _saveToFileButtonClicked(self):
        filename = self.file_dialog.getSaveFileName(self._widget, caption="Save to file",
                                                    filter="Binary Files (*.bin);;All Files (*)")
        filename = filename[0]
        if not filename.endswith('.bin'):
            filename += ".bin"

        self.save_to_file_pub.publish(String(data=filename))

    def _loadFromFileButtonClicked(self):
        filename, _ = self.file_dialog.getOpenFileName(self._widget, caption="Load from file",
                                                       filter="Binary Files (*.bin);;Text Files (*.txt);;All Files (*)")
        self.load_from_file_pub.publish(String(data=filename))

    def _updateMeasurementCombo(self, msg: MeasurementIndices):
        combo = self._widget.measurement_idx_combo_box
        cur_data = None
        if combo.currentIndex() >= 0:
            d = combo.itemData(combo.currentIndex(), QtCore.Qt.UserRole)
            if isinstance(d, tuple) and len(d) == 2:
                cur_data = d

        blocker = QtCore.QSignalBlocker(combo)
        combo.clear()
        combo.addItem("latest", (-1, -1))

        for mi in msg.measurement_indices:
            text = f"{mi.measurement_idx} - {mi.measurement_id}"
            combo.addItem(text, (int(mi.measurement_idx), int(mi.measurement_id)))

        target = cur_data if cur_data is not None else (-1, -1)
        found = False
        for i in range(combo.count()):
            if combo.itemData(i, QtCore.Qt.UserRole) == target:
                combo.setCurrentIndex(i)
                found = True
                break
        if not found:
            combo.setCurrentIndex(0)

    def _onMeasurementComboChanged(self, _idx: int):
        combo = self._widget.measurement_idx_combo_box
        if combo.currentIndex() < 0:
            return
        data = combo.itemData(combo.currentIndex(), QtCore.Qt.UserRole)
        if not (isinstance(data, tuple) and len(data) == 2):
            return
        m_idx, m_id = data
        msg = MeasurementIndex()
        msg.measurement_idx = int(m_idx)
        msg.measurement_id = int(m_id)
        self.measurement_idx_pub.publish(msg)
        self._last_published_measurement = (msg.measurement_idx, msg.measurement_id)
        loginfo("measurement_idx_to_visualize: published (%d, %d)", msg.measurement_idx, msg.measurement_id)

    def _statusCallback(self, msg):
        self.last_status_update_time = datetime.now()
        self._widget.status_label.setText(msg.data)
