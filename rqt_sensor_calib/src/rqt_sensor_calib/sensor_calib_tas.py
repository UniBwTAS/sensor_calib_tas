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
    CameraIntrinsicsStates, OptimizeIntrinsics, OptimizeIntrinsicsArray, ResetIntrinsics, UtmPoint,
    String, Empty, Bool,
    create_publisher, create_subscriber, publish, loginfo, logwarn, now_sec, stamp_to_sec, get_package_path,
    get_remote_parameter, get_topic_names
)
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation

if ROS_VERSION == "2":
    from .ros_compat import init_node
    init_node("rqt_sensor_calib")


def utm_to_geographic(easting, northing, zone, north_hemisphere):
    a = 6378137.0
    f = 1.0 / 298.257223563
    e = math.sqrt(f * (2.0 - f))
    if zone == 0:
        x = easting - 2000000.0
        y = northing - 2000000.0
        rho = math.hypot(x, y)
        t = rho * math.sqrt((1.0 + e) ** (1.0 + e) * (1.0 - e) ** (1.0 - e)) / (2.0 * a * 0.994)
        phi = math.pi / 2.0 - 2.0 * math.atan(t)
        for _ in range(20):
            phi_new = math.pi / 2.0 - 2.0 * math.atan(
                t * ((1.0 - e * math.sin(phi)) / (1.0 + e * math.sin(phi))) ** (e / 2.0))
            if abs(phi_new - phi) < 1e-15:
                phi = phi_new
                break
            phi = phi_new
        longitude = math.degrees(math.atan2(x, -y if north_hemisphere else y)) if rho > 0.0 else 0.0
        latitude = math.degrees(phi) if north_hemisphere else -math.degrees(phi)
        return latitude, longitude, longitude if north_hemisphere else -longitude
    k0 = 0.9996
    n = f / (2.0 - f)
    n2, n3, n4, n5, n6 = n ** 2, n ** 3, n ** 4, n ** 5, n ** 6
    rectifying_radius = a / (1.0 + n) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0)
    beta = [
        n / 2.0 - 2.0 / 3.0 * n2 + 37.0 / 96.0 * n3 - n4 / 360.0 - 81.0 / 512.0 * n5 + 96199.0 / 604800.0 * n6,
        n2 / 48.0 + n3 / 15.0 - 437.0 / 1440.0 * n4 + 46.0 / 105.0 * n5 - 1118711.0 / 3870720.0 * n6,
        17.0 / 480.0 * n3 - 37.0 / 840.0 * n4 - 209.0 / 4480.0 * n5 + 5569.0 / 90720.0 * n6,
        4397.0 / 161280.0 * n4 - 11.0 / 504.0 * n5 - 830251.0 / 7257600.0 * n6,
        4583.0 / 161280.0 * n5 - 108847.0 / 3991680.0 * n6,
        20648693.0 / 638668800.0 * n6,
    ]
    xi = (northing - (0.0 if north_hemisphere else 10000000.0)) / (k0 * rectifying_radius)
    eta = (easting - 500000.0) / (k0 * rectifying_radius)
    xi_p = xi
    eta_p = eta
    p_p = 1.0
    q_p = 0.0
    for j, b in enumerate(beta, start=1):
        xi_p -= b * math.sin(2 * j * xi) * math.cosh(2 * j * eta)
        eta_p -= b * math.cos(2 * j * xi) * math.sinh(2 * j * eta)
        p_p -= 2 * j * b * math.cos(2 * j * xi) * math.cosh(2 * j * eta)
        q_p += 2 * j * b * math.sin(2 * j * xi) * math.sinh(2 * j * eta)
    sinh_eta_p = math.sinh(eta_p)
    cos_xi_p = math.cos(xi_p)
    tau_p = math.sin(xi_p) / math.sqrt(sinh_eta_p ** 2 + cos_xi_p ** 2)
    tau = tau_p
    for _ in range(20):
        sigma = math.sinh(e * math.atanh(e * tau / math.sqrt(1.0 + tau ** 2)))
        tau_i = tau * math.sqrt(1.0 + sigma ** 2) - sigma * math.sqrt(1.0 + tau ** 2)
        d_tau = ((tau_p - tau_i) / math.sqrt(1.0 + tau_i ** 2)
                 * (1.0 + (1.0 - e ** 2) * tau ** 2) / ((1.0 - e ** 2) * math.sqrt(1.0 + tau ** 2)))
        tau += d_tau
        if abs(d_tau) < 1e-14:
            break
    latitude = math.degrees(math.atan(tau))
    longitude = (zone - 1) * 6.0 - 177.0 + math.degrees(math.atan2(sinh_eta_p, cos_xi_p))
    longitude = (longitude + 180.0) % 360.0 - 180.0
    convergence = math.degrees(math.atan(math.tan(xi_p) * math.tanh(eta_p)) + math.atan2(q_p, p_p))
    return latitude, longitude, convergence


class KeepOpenMenu(QtWidgets.QMenu):
    def mouseReleaseEvent(self, event):
        action = self.actionAt(event.pos())
        if action is not None and action.isCheckable() and action.isEnabled():
            action.trigger()
            event.accept()
            return
        QtWidgets.QMenu.mouseReleaseEvent(self, event)


class Dispatcher(QtCore.QObject):
    residuals_msg = QtCore.pyqtSignal(object)
    overall_residuals_msg = QtCore.pyqtSignal(object)
    board_poses_msg = QtCore.pyqtSignal(object)
    sensor_poses_msg = QtCore.pyqtSignal(object)
    detection_status_msg = QtCore.pyqtSignal(object)
    measurement_indices_msg = QtCore.pyqtSignal(object)
    intrinsics_msg = QtCore.pyqtSignal(object)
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
        self.uncertainties = {}
        self.show_vehicle_coordinates = True
        self.show_utm_coordinates = False
        self.show_geographic_coordinates = False
        self.geographic_coordinates = {}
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
        self._refreshPoses()
        self.endResetModel()
        self.layoutChanged.emit()

    def utmViewAvailable(self):
        origin = self.utm_origin
        if origin is None:
            return False
        return any(p.child_frame_id == origin.header.frame_id for p in self.original_poses)

    def computeUtmPoses(self):
        origin = self.utm_origin
        if origin is None:
            return None
        ref_from_utm = next(
            (p for p in self.original_poses if p.child_frame_id == origin.header.frame_id), None)
        if ref_from_utm is None:
            return None
        t_u = ref_from_utm.transform.translation
        q_u = ref_from_utm.transform.rotation
        r_u_inv = Rotation.from_quat([q_u.x, q_u.y, q_u.z, q_u.w]).inv()
        utm_poses = []
        for p in self.original_poses:
            t_s = p.transform.translation
            q_s = p.transform.rotation
            t_new = r_u_inv.apply([t_s.x - t_u.x, t_s.y - t_u.y, t_s.z - t_u.z])
            q_new = (r_u_inv * Rotation.from_quat([q_s.x, q_s.y, q_s.z, q_s.w])).as_quat()
            n = TransformStamped()
            n.header.frame_id = origin.header.frame_id
            n.child_frame_id = p.child_frame_id
            n.transform.translation.x = float(t_new[0])
            n.transform.translation.y = float(t_new[1])
            n.transform.translation.z = float(t_new[2])
            n.transform.rotation.x = float(q_new[0])
            n.transform.rotation.y = float(q_new[1])
            n.transform.rotation.z = float(q_new[2])
            n.transform.rotation.w = float(q_new[3])
            utm_poses.append(n)
        return utm_poses

    def anchoredPoses(self):
        origin = self.utm_origin
        if origin is None:
            return []
        return [p for p in self.original_poses if p.header.frame_id == origin.header.frame_id]

    def geographicViewAvailable(self):
        return self.utmViewAvailable() or len(self.anchoredPoses()) > 0

    def computeGeographicPoses(self):
        origin = self.utm_origin
        if origin is None:
            return None, None
        utm_poses = self.computeUtmPoses() if self.utmViewAvailable() else self.anchoredPoses()
        if not utm_poses:
            return None, None
        geographic_poses = []
        geographic_coordinates = {}
        for p in utm_poses:
            t = p.transform.translation
            q = p.transform.rotation
            latitude, longitude, convergence = utm_to_geographic(
                origin.easting + t.x, origin.northing + t.y, origin.zone, origin.north_hemisphere)
            q_new = (Rotation.from_euler('z', -convergence, degrees=True)
                     * Rotation.from_quat([q.x, q.y, q.z, q.w])).as_quat()
            n = TransformStamped()
            n.header.frame_id = origin.header.frame_id
            n.child_frame_id = p.child_frame_id
            n.transform.translation.x = float(t.x)
            n.transform.translation.y = float(t.y)
            n.transform.translation.z = float(t.z)
            n.transform.rotation.x = float(q_new[0])
            n.transform.rotation.y = float(q_new[1])
            n.transform.rotation.z = float(q_new[2])
            n.transform.rotation.w = float(q_new[3])
            geographic_poses.append(n)
            geographic_coordinates[p.child_frame_id] = (latitude, longitude)
        return geographic_poses, geographic_coordinates

    def _refreshPoses(self):
        if (self.show_vehicle_coordinates
                and len(self.poses_in_vehicle_coordinate_system) == len(self.original_poses)):
            self.poses = list(self.poses_in_vehicle_coordinate_system)
            return
        if self.show_geographic_coordinates:
            geographic_poses, geographic_coordinates = self.computeGeographicPoses()
            if geographic_poses is not None:
                self.poses = geographic_poses
                self.geographic_coordinates = geographic_coordinates
                return
        if self.show_utm_coordinates:
            utm_poses = self.computeUtmPoses()
            if utm_poses is not None:
                self.poses = utm_poses
                return
        self.poses = list(self.original_poses)

    def update(self, msg):
        if QApplication.mouseButtons() == QtCore.Qt.NoButton:
            self.beginResetModel()
            self.original_poses = list(msg.poses)
            self.poses_in_vehicle_coordinate_system = list(getattr(msg, "poses_in_vehicle_coordinate_system", []))
            self.uncertainties = {
                u.child_frame_id: list(u.sigma) for u in getattr(msg, "uncertainties", [])
            }
            self._refreshPoses()
            self.endResetModel()

            self.layoutChanged.emit()

    def setShowVehicleCoordinates(self, show_vehicle_coordinates: bool):
        if self.show_vehicle_coordinates == show_vehicle_coordinates:
            return

        self.beginResetModel()
        self.show_vehicle_coordinates = show_vehicle_coordinates
        if self.show_vehicle_coordinates:
            self.show_utm_coordinates = False
            self.show_geographic_coordinates = False
        self._refreshPoses()
        self.endResetModel()

        self.layoutChanged.emit()

    def setShowUtmCoordinates(self, show_utm_coordinates: bool):
        if self.show_utm_coordinates == show_utm_coordinates:
            return

        self.beginResetModel()
        self.show_utm_coordinates = show_utm_coordinates
        if self.show_utm_coordinates:
            self.show_vehicle_coordinates = False
            self.show_geographic_coordinates = False
        self._refreshPoses()
        self.endResetModel()

        self.layoutChanged.emit()

    def setShowGeographicCoordinates(self, show_geographic_coordinates: bool):
        if self.show_geographic_coordinates == show_geographic_coordinates:
            return

        self.beginResetModel()
        self.show_geographic_coordinates = show_geographic_coordinates
        if self.show_geographic_coordinates:
            self.show_vehicle_coordinates = False
            self.show_utm_coordinates = False
        self._refreshPoses()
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
                    return "wgs84" if self.show_geographic_coordinates else "utm"
                return pose.header.frame_id
            elif col == 1:
                return pose.child_frame_id
            elif col == 2:
                origin = self.utm_origin
                if (origin is not None and not self.show_vehicle_coordinates
                        and pose.header.frame_id == origin.header.frame_id):
                    if self.show_geographic_coordinates and pose.child_frame_id in self.geographic_coordinates:
                        latitude, longitude = self.geographic_coordinates[pose.child_frame_id]
                        text = "lat: %.8f, lon: %.8f, alt: %.3f" % (latitude, longitude, origin.altitude + t.z)
                    else:
                        text = "E: %.3f, N: %.3f, alt: %.3f" % (
                            origin.easting + t.x, origin.northing + t.y, origin.altitude + t.z)
                else:
                    text = "x: %.3f, y: %.3f, z: %.3f" % (t.x, t.y, t.z)
                sigma = self.uncertainties.get(pose.child_frame_id)
                if sigma and not self.show_utm_coordinates and not self.show_geographic_coordinates and any(value > 0.0 for value in sigma):
                    text += "\n\u00b1%.3f, \u00b1%.3f, \u00b1%.3f" % (sigma[0], sigma[1], sigma[2])
                return text
            elif col == 3:
                text = "r: %.3f, p: %.3f, y: %.3f" % (euler[0], euler[1], euler[2])
                sigma = self.uncertainties.get(pose.child_frame_id)
                if sigma and not self.show_utm_coordinates and not self.show_geographic_coordinates and any(value > 0.0 for value in sigma):
                    text += "\n\u00b1%.3f, \u00b1%.3f, \u00b1%.3f" % tuple(
                        math.degrees(value) for value in sigma[3:6])
                return text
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

        if role == QtCore.Qt.ToolTipRole and col in (2, 3):
            sigma = self.uncertainties.get(pose.child_frame_id)
            if sigma and any(value > 0.0 for value in sigma):
                if col == 2:
                    return "sigma: x: %.4f, y: %.4f, z: %.4f m" % (sigma[0], sigma[1], sigma[2])
                return "sigma: r: %.4f, p: %.4f, y: %.4f deg" % tuple(math.degrees(v) for v in sigma[3:6])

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



class CameraModelDelegate(QtWidgets.QStyledItemDelegate):
    def createEditor(self, parent, option, index):
        editor = QtWidgets.QComboBox(parent)
        editor.addItems(["plumb_bob", "rational_polynomial"])
        editor.activated.connect(lambda _i: self.commitData.emit(editor))
        return editor

    def setEditorData(self, editor, index):
        editor.setCurrentText(index.data(QtCore.Qt.EditRole))

    def setModelData(self, editor, model, index):
        model.setData(index, editor.currentText(), QtCore.Qt.EditRole)


class OptimizeIntrinsicsDelegate(QtWidgets.QStyledItemDelegate):
    def __init__(self, parent=None):
        super().__init__(parent)

    def createEditor(self, parent, option, index):
        w = QtWidgets.QWidget(parent)
        k = QtWidgets.QCheckBox("K", w)
        d = QtWidgets.QCheckBox("D", w)

        k.toggled.connect(lambda _c: self.commitData.emit(w))
        d.toggled.connect(lambda _c: self.commitData.emit(w))

        lay = QtWidgets.QHBoxLayout(w)
        lay.setContentsMargins(4, 0, 4, 0)
        lay.setSpacing(6)
        lay.addWidget(k)
        lay.addWidget(d)
        return w

    def setEditorData(self, editor, index):
        mask = index.model().data(index, QtCore.Qt.EditRole)
        editor.setEnabled(mask is not None)
        mask = int(mask or 0)
        for i in range(editor.layout().count()):
            cb = editor.layout().itemAt(i).widget()
            blocker = QtCore.QSignalBlocker(cb)
            cb.setChecked(bool(mask & (1 << i)))

    def setModelData(self, editor, model, index):
        mask = 0
        for i in range(editor.layout().count()):
            cb = editor.layout().itemAt(i).widget()
            if cb.isChecked():
                mask |= 1 << i
        model.setData(index, mask, QtCore.Qt.EditRole)

    def updateEditorGeometry(self, editor, option, index):
        editor.setGeometry(option.rect)


class IntrinsicsTableModel(MyTableModel):
    COL_CAMERA = 0
    COL_MODEL = 1
    COL_OPTIMIZE = 2
    COL_FX = 3
    COL_FY = 4
    COL_CX = 5
    COL_CY = 6
    COL_D = 7
    COL_SNAPSHOTS = 8

    def __init__(self, parent=None, *args):
        super(IntrinsicsTableModel, self).__init__()
        self.states = []
        self.auto_measure_active = False
        self.header_labels = [
            "Camera", "Model", "Optimize", "fx", "fy", "cx", "cy", "Distortion", "Snapshots"
        ]
        self.optimize_pub = create_publisher('/sensor_calib/extrinsic_sensor_calib/requests/intrinsics_to_optimize',
                                             OptimizeIntrinsicsArray,
                                             queue_size=1)

    def update(self, msg):
        if QApplication.mouseButtons() == QtCore.Qt.NoButton:
            self.beginResetModel()
            self.states = list(msg.states)
            self.auto_measure_active = getattr(msg, 'auto_measure_active', False)
            self.endResetModel()
            self.layoutChanged.emit()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.states)

    def _publishOptimizeStates(self):
        msg = OptimizeIntrinsicsArray()
        for state in self.states:
            camera = OptimizeIntrinsics()
            camera.frame_id = state.frame_id
            camera.camera_model = state.current.camera_model
            camera.optimize_k = state.optimize_k
            camera.optimize_d = state.optimize_d
            msg.cameras.append(camera)
        self.optimize_pub.publish(msg)

    def setData(self, index, value, role):
        if not index.isValid():
            return False

        state = self.states[index.row()]
        if role == QtCore.Qt.EditRole and index.column() == self.COL_OPTIMIZE:
            mask = int(value)
            state.optimize_k = bool(mask & 1)
            state.optimize_d = bool(mask & 2)
            self._publishOptimizeStates()
            self.dataChanged.emit(index, index)
            return True

        if role == QtCore.Qt.EditRole and index.column() == self.COL_MODEL:
            state.current.camera_model = str(value)
            self._publishOptimizeStates()
            self.dataChanged.emit(index, index)
            return True

        return MyTableModel.setData(self, index, value, role)

    def data(self, index, role=QtCore.Qt.DisplayRole):
        col = index.column()
        state = self.states[index.row()]

        if role == QtCore.Qt.EditRole and col == self.COL_OPTIMIZE:
            if not state.optimizable:
                return None
            return (1 if state.optimize_k else 0) | (2 if state.optimize_d else 0)

        if role in (QtCore.Qt.DisplayRole, QtCore.Qt.EditRole):
            if col == self.COL_CAMERA:
                return state.frame_id
            elif col == self.COL_MODEL:
                return state.current.camera_model
            elif col in (self.COL_FX, self.COL_FY, self.COL_CX, self.COL_CY):
                if not any(state.current.k):
                    return "\u2014"
                idx = col - self.COL_FX
                text = "%.2f" % state.current.k[idx]
                if state.sigma_k[idx] > 0.0:
                    text += "\n\u00b1%.3f" % state.sigma_k[idx]
                return text
            elif col == self.COL_D:
                if not any(state.current.k):
                    return "not initialized (no image size yet)"
                num_distortion = 8 if state.current.camera_model == "rational_polynomial" else 5
                d_names = ["k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"]
                text = ", ".join("%s: %.4f" % (name, value) for name, value
                                 in zip(d_names, state.current.d[:num_distortion]))
                if any(state.sigma_d):
                    text += "\n" + ", ".join("\u00b1%.4f" % sigma for sigma in state.sigma_d[:num_distortion])
                return text
            elif col == self.COL_SNAPSHOTS:
                return int(state.num_handheld_snapshots)

        return QtCore.QVariant()

    def flags(self, index):
        state = self.states[index.row()]
        col = index.column()
        base = MyTableModel.flags(self, index)
        if col == self.COL_OPTIMIZE:
            return base | QtCore.Qt.ItemIsEditable
        if col == self.COL_MODEL and state.optimizable:
            return base | QtCore.Qt.ItemIsEditable
        return base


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
        self._widget.sensor_poses_table_view.verticalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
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


        self.intrinsics_model = IntrinsicsTableModel()
        self._widget.intrinsics_table_view.setModel(self.intrinsics_model)
        self._widget.intrinsics_table_view.verticalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        for col in range(len(self.intrinsics_model.header_labels)):
            self._widget.intrinsics_table_view.horizontalHeader().setSectionResizeMode(
                col, QHeaderView.ResizeToContents)
        self._widget.intrinsics_table_view.horizontalHeader().setSectionResizeMode(
            IntrinsicsTableModel.COL_D, QHeaderView.Stretch)
        self.camera_model_delegate = CameraModelDelegate(self._widget.intrinsics_table_view)
        self._widget.intrinsics_table_view.setItemDelegateForColumn(
            IntrinsicsTableModel.COL_MODEL, self.camera_model_delegate)
        self.optimize_intrinsics_delegate = OptimizeIntrinsicsDelegate(self._widget.intrinsics_table_view)
        self._widget.intrinsics_table_view.setItemDelegateForColumn(
            IntrinsicsTableModel.COL_OPTIMIZE, self.optimize_intrinsics_delegate)

        def _open_all_intrinsics():
            for r in range(self.intrinsics_model.rowCount()):
                self._widget.intrinsics_table_view.openPersistentEditor(
                    self.intrinsics_model.index(r, IntrinsicsTableModel.COL_OPTIMIZE))
                self._widget.intrinsics_table_view.openPersistentEditor(
                    self.intrinsics_model.index(r, IntrinsicsTableModel.COL_MODEL))

        self.intrinsics_model.rowsInserted.connect(lambda _p, _f, _l: _open_all_intrinsics())
        self.intrinsics_model.modelReset.connect(_open_all_intrinsics)
        self.intrinsics_model.layoutChanged.connect(_open_all_intrinsics)
        self._widget.intrinsics_table_view.setEditTriggers(
            QtWidgets.QAbstractItemView.DoubleClicked | QtWidgets.QAbstractItemView.SelectedClicked)
        self._widget.intrinsics_table_view.setContextMenuPolicy(QtCore.Qt.CustomContextMenu)
        self._widget.intrinsics_table_view.customContextMenuRequested.connect(self._showIntrinsicsContextMenu)

        self.reset_intrinsics_pub = create_publisher(
            '/sensor_calib/extrinsic_sensor_calib/requests/reset_intrinsics', ResetIntrinsics, queue_size=1)
        self.compute_uncertainties_pub = create_publisher(
            '/sensor_calib/extrinsic_sensor_calib/requests/compute_uncertainties', Empty, queue_size=1)
        self.write_camera_info_yaml_pub = create_publisher(
            '/sensor_calib/extrinsic_sensor_calib/requests/write_camera_info_yaml', String, queue_size=1)
        self.auto_measure_pub = create_publisher(
            '/sensor_calib/extrinsic_sensor_calib/requests/auto_measure', Bool, queue_size=1)

        self._widget.auto_measure_button.toggled.connect(self._toggleAutoMeasure)
        self._widget.compute_uncertainties_button.clicked.connect(
            lambda: self.compute_uncertainties_pub.publish(Empty()))
        self._widget.write_camera_info_yaml_button.clicked.connect(self._writeCameraInfoYaml)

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
        self.copy_use_utm_coordinates = False
        self.copy_use_geographic_coordinates = False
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

        self.show_pose_utm_action = QAction("Show pose in UTM coordinates", self)
        self.show_pose_utm_action.setCheckable(True)
        self.show_pose_utm_action.setChecked(False)
        self.show_pose_utm_action.triggered.connect(self._showPoseInUtmCoordinates)

        self.show_pose_geographic_action = QAction("Show pose in WGS84", self)
        self.show_pose_geographic_action.setCheckable(True)
        self.show_pose_geographic_action.setChecked(False)
        self.show_pose_geographic_action.triggered.connect(self._showPoseInGeographicCoordinates)

        self.show_pose_action_group = QtWidgets.QActionGroup(self)
        self.show_pose_action_group.setExclusive(True)
        self.show_pose_action_group.addAction(self.show_pose_action)
        self.show_pose_action_group.addAction(self.show_pose_vehicle_action)
        self.show_pose_action_group.addAction(self.show_pose_utm_action)
        self.show_pose_action_group.addAction(self.show_pose_geographic_action)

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

        self.copy_full_pose_action = QAction("Full pose", self)
        self.copy_full_pose_action.setCheckable(True)
        self.copy_full_pose_action.setChecked(True)
        self.copy_full_pose_action.triggered.connect(self._setCopyFrameFull)

        self.copy_use_vehicle_coordinates_action = QAction("Vehicle coordinate axes convention (ISO 8855)", self)
        self.copy_use_vehicle_coordinates_action.setCheckable(True)
        self.copy_use_vehicle_coordinates_action.setChecked(False)
        self.copy_use_vehicle_coordinates_action.triggered.connect(self._setCopyFrameVehicle)

        self.copy_use_utm_coordinates_action = QAction("UTM coordinates", self)
        self.copy_use_utm_coordinates_action.setCheckable(True)
        self.copy_use_utm_coordinates_action.setChecked(False)
        self.copy_use_utm_coordinates_action.triggered.connect(self._setCopyFrameUtm)

        self.copy_use_geographic_coordinates_action = QAction("WGS84", self)
        self.copy_use_geographic_coordinates_action.setCheckable(True)
        self.copy_use_geographic_coordinates_action.setChecked(False)
        self.copy_use_geographic_coordinates_action.triggered.connect(self._setCopyFrameGeographic)

        self.copy_frame_action_group = QtWidgets.QActionGroup(self)
        self.copy_frame_action_group.setExclusive(True)
        self.copy_frame_action_group.addAction(self.copy_full_pose_action)
        self.copy_frame_action_group.addAction(self.copy_use_vehicle_coordinates_action)
        self.copy_frame_action_group.addAction(self.copy_use_utm_coordinates_action)
        self.copy_frame_action_group.addAction(self.copy_use_geographic_coordinates_action)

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
        self._disp.sensor_poses_msg.connect(self._applyUtmViewDefault, QtCore.Qt.QueuedConnection)
        self._disp.detection_status_msg.connect(self.detection_status_model.update, QtCore.Qt.QueuedConnection)
        self._disp.measurement_indices_msg.connect(self._updateMeasurementCombo, QtCore.Qt.QueuedConnection)
        self._disp.intrinsics_msg.connect(self.intrinsics_model.update, QtCore.Qt.QueuedConnection)
        self._disp.intrinsics_msg.connect(self._updateAutoMeasureButton, QtCore.Qt.QueuedConnection)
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
        self.subs.append(create_subscriber("/sensor_calib/extrinsic_sensor_calib/intrinsics",
                                          CameraIntrinsicsStates, lambda m: self._disp.intrinsics_msg.emit(m), latched=True))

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
            if self.copy_use_geographic_coordinates and self.sensor_poses_model.geographicViewAvailable():
                self._copyGeographicPoseToClipboard(self.sensor_poses_model.poses[row].child_frame_id)
                return
            if self.copy_use_vehicle_coordinates:
                if row >= len(self.sensor_poses_model.poses_in_vehicle_coordinate_system):
                    return
                pose = self.sensor_poses_model.poses_in_vehicle_coordinate_system[row]
            elif self.copy_use_utm_coordinates and self.sensor_poses_model.utmViewAvailable():
                utm_poses = self.sensor_poses_model.computeUtmPoses()
                if utm_poses is None or row >= len(utm_poses):
                    return
                pose = utm_poses[row]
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

    def _copyGeographicPoseToClipboard(self, child_frame_id):
        geographic_poses, geographic_coordinates = self.sensor_poses_model.computeGeographicPoses()
        if geographic_poses is None:
            return
        pose = next((p for p in geographic_poses if p.child_frame_id == child_frame_id), None)
        if pose is None:
            return
        latitude, longitude = geographic_coordinates[child_frame_id]
        altitude = self.sensor_poses_model.utm_origin.altitude + pose.transform.translation.z
        q = pose.transform.rotation
        if self.copy_use_quaternions:
            pose_str = "pose: {{latitude: {0:.9f}, longitude: {1:.9f}, altitude: {2:.6f}, q_x: {3:.16f}, q_y: {4:.16f}, q_z: {5:.16f}, q_w: {6:.16f}}}".format(
                latitude, longitude, altitude, q.x, q.y, q.z, q.w)
        else:
            euler = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz', degrees=self.copy_use_degrees)
            pose_str = "pose: {{latitude: {0:.9f}, longitude: {1:.9f}, altitude: {2:.6f}, roll: {3:.16f}, pitch: {4:.16f}, yaw: {5:.16f}}}".format(
                latitude, longitude, altitude, euler[0], euler[1], euler[2])
        QApplication.clipboard().setText(pose_str)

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

    def _setCopyFrameFull(self):
        self.copy_use_vehicle_coordinates = False
        self.copy_use_utm_coordinates = False
        self.copy_use_geographic_coordinates = False
        self.copy_use_inverse_pose_action.setEnabled(True)

    def _setCopyFrameVehicle(self):
        self.copy_use_vehicle_coordinates = True
        self.copy_use_utm_coordinates = False
        self.copy_use_geographic_coordinates = False
        self.copy_use_inverse_pose_action.setEnabled(True)

    def _setCopyFrameUtm(self):
        self.copy_use_vehicle_coordinates = False
        self.copy_use_utm_coordinates = True
        self.copy_use_geographic_coordinates = False
        self.copy_use_inverse_pose_action.setEnabled(True)

    def _setCopyFrameGeographic(self):
        self.copy_use_vehicle_coordinates = False
        self.copy_use_utm_coordinates = False
        self.copy_use_geographic_coordinates = True
        self.copy_use_inverse_pose_action.setEnabled(False)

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


    def _toggleAutoMeasure(self, active):
        self.auto_measure_pub.publish(Bool(data=active) if ROS_VERSION == "2" else Bool(active))
        self._widget.auto_measure_button.setText("Stop auto-capture" if active else "Start auto-capture")

    def _updateAutoMeasureButton(self, msg):
        active = getattr(msg, 'auto_measure_active', False)
        button = self._widget.auto_measure_button
        if button.isChecked() != active:
            button.blockSignals(True)
            button.setChecked(active)
            button.blockSignals(False)
            button.setText("Stop auto-capture" if active else "Start auto-capture")

    def _writeCameraInfoYaml(self):
        directory = QFileDialog.getExistingDirectory(
            self._widget, caption="Directory of the camera_info yaml files (yaml_file per camera)",
            directory=getattr(self, "_camera_info_yaml_dir", QtCore.QDir.homePath()))
        if not directory:
            return
        self._camera_info_yaml_dir = directory
        self.write_camera_info_yaml_pub.publish(String(data=directory))

    def _showIntrinsicsContextMenu(self, pos):
        index = self._widget.intrinsics_table_view.indexAt(pos)
        if not index.isValid():
            return
        state = self.intrinsics_model.states[index.row()]

        menu = QtWidgets.QMenu()
        reset_trivial_action = menu.addAction("Reset to trivial initialization")
        reset_camera_info_action = menu.addAction("Reset to camera_info")
        copy_action = menu.addAction("Copy intrinsics (yaml)")
        copy_values_action = menu.addAction("Copy intrinsics (values only)")
        chosen = menu.exec_(self._widget.intrinsics_table_view.viewport().mapToGlobal(pos))

        if chosen in (reset_trivial_action, reset_camera_info_action):
            msg = ResetIntrinsics()
            msg.frame_id = state.frame_id
            msg.mode = ResetIntrinsics.MODE_TRIVIAL if chosen == reset_trivial_action \
                else ResetIntrinsics.MODE_CAMERA_INFO
            self.reset_intrinsics_pub.publish(msg)
        elif chosen == copy_action:
            num_distortion = 8 if state.current.camera_model == "rational_polynomial" else 5
            k = state.current.k
            lines = [
                "camera_name: %s" % state.frame_id,
                "camera_matrix:",
                "  rows: 3",
                "  cols: 3",
                "  data: [%r, 0, %r, 0, %r, %r, 0, 0, 1]" % (k[0], k[2], k[1], k[3]),
                "distortion_model: %s" % state.current.camera_model,
                "distortion_coefficients:",
                "  rows: 1",
                "  cols: %d" % num_distortion,
                "  data: [%s]" % ", ".join(repr(value) for value in state.current.d[:num_distortion]),
            ]
            QApplication.clipboard().setText("\n".join(lines))
        elif chosen == copy_values_action:
            num_distortion = 8 if state.current.camera_model == "rational_polynomial" else 5
            labels = ['fx', 'fy', 'cx', 'cy'] + ['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6'][:num_distortion]
            values = list(state.current.k) + list(state.current.d[:num_distortion])
            QApplication.clipboard().setText(
                ", ".join("%s=%r" % (label, value) for label, value in zip(labels, values)))

    def _showSensorPosesContextMenu(self, pos):
        menu = QtWidgets.QMenu(self._widget.sensor_poses_table_view)

        menu.addAction(self.show_pose_action)
        menu.addAction(self.show_pose_vehicle_action)
        self.show_pose_utm_action.setEnabled(self.sensor_poses_model.utmViewAvailable())
        menu.addAction(self.show_pose_utm_action)
        self.show_pose_geographic_action.setEnabled(self.sensor_poses_model.geographicViewAvailable())
        menu.addAction(self.show_pose_geographic_action)
        menu.addSeparator()

        copy_submenu = KeepOpenMenu("Copy sensor pose", menu)
        menu.addMenu(copy_submenu)
        copy_submenu.addAction(self.copy_sensor_pose_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_use_quaternions_action)
        copy_submenu.addAction(self.copy_use_euler_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_use_degrees_action)
        copy_submenu.addAction(self.copy_use_radians_action)
        copy_submenu.addSeparator()
        copy_submenu.addAction(self.copy_full_pose_action)
        copy_submenu.addAction(self.copy_use_vehicle_coordinates_action)
        self.copy_use_utm_coordinates_action.setEnabled(
            self.sensor_poses_model.utmViewAvailable()
            or any(p.header.frame_id == (self.sensor_poses_model.utm_origin.header.frame_id
                                         if self.sensor_poses_model.utm_origin else None)
                   for p in self.sensor_poses_model.original_poses))
        copy_submenu.addAction(self.copy_use_utm_coordinates_action)
        self.copy_use_geographic_coordinates_action.setEnabled(self.sensor_poses_model.geographicViewAvailable())
        copy_submenu.addAction(self.copy_use_geographic_coordinates_action)
        copy_submenu.addSeparator()
        self.copy_use_inverse_pose_action.setEnabled(not self.copy_use_geographic_coordinates)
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

    def _applyUtmViewDefault(self, _msg=None):
        if self.utm_view_default_applied:
            return
        origin = self.sensor_poses_model.utm_origin
        if origin is None:
            return
        if any(p.header.frame_id == origin.header.frame_id
               for p in self.sensor_poses_model.original_poses):
            self.utm_view_default_applied = True
            self._showPose()

    def _showPose(self):
        self.show_pose_action.setChecked(True)
        self.show_pose_vehicle_action.setChecked(False)
        self.show_pose_utm_action.setChecked(False)
        self.show_pose_geographic_action.setChecked(False)
        self.sensor_poses_model.setShowGeographicCoordinates(False)
        self.sensor_poses_model.setShowUtmCoordinates(False)
        self.sensor_poses_model.setShowVehicleCoordinates(False)

    def _showPoseInVehicleCoordinates(self):
        self.show_pose_action.setChecked(False)
        self.show_pose_vehicle_action.setChecked(True)
        self.show_pose_utm_action.setChecked(False)
        self.show_pose_geographic_action.setChecked(False)
        self.sensor_poses_model.setShowGeographicCoordinates(False)
        self.sensor_poses_model.setShowUtmCoordinates(False)
        self.sensor_poses_model.setShowVehicleCoordinates(True)

    def _showPoseInUtmCoordinates(self):
        self.show_pose_action.setChecked(False)
        self.show_pose_vehicle_action.setChecked(False)
        self.show_pose_utm_action.setChecked(True)
        self.show_pose_geographic_action.setChecked(False)
        self.sensor_poses_model.setShowGeographicCoordinates(False)
        self.sensor_poses_model.setShowVehicleCoordinates(False)
        self.sensor_poses_model.setShowUtmCoordinates(True)

    def _showPoseInGeographicCoordinates(self):
        self.show_pose_action.setChecked(False)
        self.show_pose_vehicle_action.setChecked(False)
        self.show_pose_utm_action.setChecked(False)
        self.show_pose_geographic_action.setChecked(True)
        self.sensor_poses_model.setShowVehicleCoordinates(False)
        self.sensor_poses_model.setShowUtmCoordinates(False)
        self.sensor_poses_model.setShowGeographicCoordinates(True)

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
        if not filename:
            return
        if not filename.endswith('.bin'):
            filename += ".bin"

        self.save_to_file_pub.publish(String(data=filename))

    def _loadFromFileButtonClicked(self):
        filename, _ = self.file_dialog.getOpenFileName(self._widget, caption="Load from file",
                                                       filter="Binary Files (*.bin);;Text Files (*.txt);;All Files (*)")
        if not filename:
            return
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
