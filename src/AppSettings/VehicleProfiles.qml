import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

SettingsPage {
    id: root
    objectName: "settingsPage_VehicleProfiles"

    readonly property var manager: QGroundControl.multiVehicleManager.vehicleProfileManager
    readonly property var vehicle: QGroundControl.multiVehicleManager.activeVehicle
    readonly property var cameraCatalog: QGroundControl.multiVehicleManager.offlineEditingVehicle.staticCameraList
    readonly property var presenceValues: ["unknown", "present", "absent"]
    readonly property var presenceLabels: [qsTr("Unknown"), qsTr("Installed"), qsTr("Not installed")]
    readonly property var yesNoValues: ["unknown", "yes", "no"]
    readonly property var yesNoLabels: [qsTr("Unknown"), qsTr("Yes"), qsTr("No")]

    property string selectedId: ""
    property var equipment: ({
        version: 1,
        cameras: { presence: "unknown", items: [] },
        gimbals: { presence: "unknown", items: [] }
    })
    property var baseEquipment: equipment   // The saved equipment the edits started from
    property bool backgroundUpdate: false   // Equipment was detected while there were unsaved edits
    property var vehicleInfo: null
    property int cameraIndex: -1
    property int gimbalIndex: -1
    property bool dirty: false
    property string validationMessage: ""

    function profileIndex(id) {
        for (let i = 0; i < manager.profiles.length; ++i) {
            if (manager.profiles[i].id === id) {
                return i
            }
        }
        return -1
    }

    function loadProfile(id, keepSelection) {
        const index = profileIndex(id)
        selectedId = index >= 0 ? id : ""
        equipment = savedEquipment(selectedId)
        baseEquipment = savedEquipment(selectedId)
        const cameraCount = equipment.cameras.items.length
        const gimbalCount = equipment.gimbals.items.length
        cameraIndex = keepSelection && cameraIndex >= 0 && cameraIndex < cameraCount ? cameraIndex : (cameraCount ? 0 : -1)
        gimbalIndex = keepSelection && gimbalIndex >= 0 && gimbalIndex < gimbalCount ? gimbalIndex : (gimbalCount ? 0 : -1)
        dirty = false
        backgroundUpdate = false
        validationMessage = ""
    }

    function uniqueId(group, prefix) {
        let number = 1
        while (group.items.some(item => item.id === prefix + number)) {
            ++number
        }
        return prefix + number
    }

    function setPresence(group, value) {
        const copy = JSON.parse(JSON.stringify(equipment))
        copy[group].presence = value
        equipment = copy
        dirty = true
    }

    function setField(group, index, key, value) {
        if (index >= 0) {
            const copy = JSON.parse(JSON.stringify(equipment))
            copy[group].items[index][key] = value
            equipment = copy
            dirty = true
        }
    }

    function addItem(group, item) {
        const copy = JSON.parse(JSON.stringify(equipment))
        copy[group].presence = "present"
        copy[group].items.push(item)
        equipment = copy
        if (group === "cameras") {
            cameraIndex = copy.cameras.items.length - 1
        } else {
            gimbalIndex = copy.gimbals.items.length - 1
        }
        dirty = true
    }

    function removeItem(group, index) {
        if (index < 0) {
            return
        }
        const copy = JSON.parse(JSON.stringify(equipment))
        const removed = copy[group].items.splice(index, 1)[0]
        if (group === "cameras") {
            for (const gimbal of copy.gimbals.items) {
                gimbal.cameraIds = (gimbal.cameraIds || []).filter(id => id !== removed.id)
            }
        }
        equipment = copy
        if (group === "cameras") {
            cameraIndex = Math.min(index, copy.cameras.items.length - 1)
        } else {
            gimbalIndex = Math.min(index, copy.gimbals.items.length - 1)
        }
        dirty = true
    }

    function itemNames(group) {
        return equipment[group].items.map(item => item.label || item.model || item.id)
    }

    function cameraGimbalIndex() {
        if (cameraIndex < 0) {
            return 0
        }
        const id = equipment.cameras.items[cameraIndex].id
        const index = equipment.gimbals.items.findIndex(gimbal => (gimbal.cameraIds || []).includes(id))
        return index + 1
    }

    function setCameraGimbal(index) {
        const id = equipment.cameras.items[cameraIndex].id
        for (let i = 0; i < equipment.gimbals.items.length; ++i) {
            const gimbal = equipment.gimbals.items[i]
            gimbal.cameraIds = (gimbal.cameraIds || []).filter(cameraId => cameraId !== id)
            if (i === index - 1) {
                gimbal.cameraIds.push(id)
            }
        }
        dirty = true
    }

    function refreshVehicleInfo() {
        vehicleInfo = vehicle ? manager.infoForVehicle(vehicle) : null
    }

    function savedEquipment(id) {
        const index = profileIndex(id)
        const saved = index >= 0 ? manager.profiles[index].equipment : {}
        return saved && saved.version === 1 ? JSON.parse(JSON.stringify(saved)) : {
            version: 1,
            cameras: { presence: "unknown", items: [] },
            gimbals: { presence: "unknown", items: [] }
        }
    }

    // Detection only adds equipment, so the edits are kept and what was added in the background is added to them
    function addBackgroundAdditions(target) {
        const saved = savedEquipment(selectedId)
        for (const group of ["cameras", "gimbals"]) {
            const known = baseEquipment[group].items.map(item => item.id).concat(target[group].items.map(item => item.id))
            for (const item of saved[group].items) {
                if (known.includes(item.id) || target[group].presence === "absent") {
                    continue
                }
                target[group].items.push(item)
                target[group].presence = "present"
            }
        }
        const cameraIds = target.cameras.items.map(camera => camera.id)
        const linked = []
        for (const gimbal of target.gimbals.items) {
            gimbal.cameraIds = (gimbal.cameraIds || []).filter(id => cameraIds.includes(id) && !linked.includes(id))
            linked.push(...gimbal.cameraIds)
        }
    }

    function applyCatalogCamera(index) {
        if (index < 0 || cameraIndex < 0) {
            return
        }
        const source = cameraCatalog[index]
        const camera = equipment.cameras.items[cameraIndex]
        camera.make = source.brand
        camera.model = source.model
        camera.catalogName = source.canonicalName
        camera.sensorWidthMm = source.sensorWidth
        camera.sensorHeightMm = source.sensorHeight
        camera.imageWidthPx = source.imageWidth
        camera.imageHeightPx = source.imageHeight
        camera.focalLengthMm = source.focalLength
        camera.orientation = source.landscape ? "landscape" : "portrait"
        camera.orientationFixed = source.fixedOrientation ? "yes" : "no"
        camera.minPhotoIntervalSec = source.minTriggerInterval > 0 ? source.minTriggerInterval : null
        equipment = JSON.parse(JSON.stringify(equipment))
        dirty = true
    }

    function save() {
        const copy = JSON.parse(JSON.stringify(equipment))
        addBackgroundAdditions(copy)
        const cameraFields = ["sensorWidthMm", "sensorHeightMm", "imageWidthPx", "imageHeightPx",
                              "focalLengthMm", "minPhotoIntervalSec", "minFocalLengthMm", "maxFocalLengthMm"]
        const gimbalFields = ["pitchMinDeg", "pitchMaxDeg", "rollMinDeg", "rollMaxDeg", "yawMinDeg", "yawMaxDeg"]
        for (const entry of [{ group: copy.cameras, fields: cameraFields }, { group: copy.gimbals, fields: gimbalFields }]) {
            const group = entry.group
            for (const item of group.items) {
                for (const key of entry.fields) {
                    if (item[key] === undefined || item[key] === null || item[key] === "") {
                        item[key] = null
                        continue
                    }
                    const value = Number(item[key])
                    const positive = cameraFields.includes(key)
                    const integer = ["imageWidthPx", "imageHeightPx"].includes(key)
                    if (!Number.isFinite(value) || (positive && value <= 0) ||
                            (integer && !Number.isInteger(value))) {
                        validationMessage = qsTr("Enter valid positive camera dimensions, focal length and trigger interval. Image dimensions must be whole pixels.")
                        return
                    }
                    if (item.minFocalLengthMm != null && item.maxFocalLengthMm != null &&
                            item.minFocalLengthMm > item.maxFocalLengthMm) {
                        validationMessage = qsTr("Minimum focal length cannot exceed maximum focal length.")
                        return
                    }
                    item[key] = value
                }
                for (const axis of ["pitch", "roll", "yaw"]) {
                    const min = item[axis + "MinDeg"]
                    const max = item[axis + "MaxDeg"]
                    if (min !== null && max !== null && min !== undefined && max !== undefined && min > max) {
                        validationMessage = qsTr("A gimbal axis minimum cannot exceed its maximum.")
                        return
                    }
                }
            }
        }
        validationMessage = ""
        if (manager.saveEquipment(selectedId, copy)) {
            loadProfile(selectedId)
        }
    }

    Component.onCompleted: {
        refreshVehicleInfo()
        if (vehicleInfo && vehicleInfo.status === "matched") {
            loadProfile(vehicleInfo.profileId)
        } else {
            loadProfile("")
        }
    }

    onVehicleChanged: refreshVehicleInfo()

    Connections {
        target: root.manager
        function onVehicleProfileStateChanged(changedVehicle) {
            if (changedVehicle === root.vehicle) {
                root.refreshVehicleInfo()
            }
        }
        function onProfilesChanged() {
            if (root.profileIndex(root.selectedId) < 0) {
                root.loadProfile("")
            } else if (!root.dirty) {
                root.loadProfile(root.selectedId, true)
            } else if (JSON.stringify(root.savedEquipment(root.selectedId)) !== JSON.stringify(root.baseEquipment)) {
                root.backgroundUpdate = true
            }
        }
    }

    QGCLabel {
        Layout.fillWidth: true
        text: qsTr("Vehicle Profiles")
        font.bold: true
    }

    QGCLabel {
        objectName: "vehicleProfilesSyncingNotice"
        Layout.fillWidth: true
        wrapMode: Text.WordWrap
        text: qsTr("Vehicle profiles cannot be changed while a connected vehicle is syncing.")
        visible: root.manager.editingLocked
    }

    ColumnLayout {
        objectName: "vehicleProfilesContent"
        Layout.fillWidth: true
        spacing: ScreenTools.defaultFontPixelHeight
        enabled: !root.manager.editingLocked

        RowLayout {
            Layout.fillWidth: true
            QGCComboBox {
                id: profiles
                objectName: "vehicleProfilesSelect"
                Layout.fillWidth: true
                enabled: !root.dirty
                model: root.manager.profiles
                textRole: "name"
                valueRole: "id"
                currentIndex: root.profileIndex(root.selectedId)
                onActivated: root.loadProfile(currentValue)
            }
            QGCButton {
                text: qsTr("Discard Changes")
                visible: root.dirty
                onClicked: root.loadProfile(root.selectedId)
            }
        }

        QGCLabel {
            objectName: "vehicleProfilesEmptyNotice"
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            text: qsTr("A profile is created automatically the first time a vehicle connects.")
            visible: root.manager.profiles.length === 0
        }

        RowLayout {
            Layout.fillWidth: true
            visible: root.selectedId !== ""
            QGCTextField {
                id: profileName
                objectName: "vehicleProfilesNewName"
                Layout.fillWidth: true
                placeholderText: root.selectedId !== "" ? root.manager.profiles[root.profileIndex(root.selectedId)].name : ""
                enabled: !root.dirty
            }
            QGCButton {
                objectName: "vehicleProfilesRename"
                text: qsTr("Rename")
                enabled: !root.dirty && profileName.text.trim().length > 0
                onClicked: {
                    if (root.manager.renameProfile(root.selectedId, profileName.text)) {
                        profileName.clear()
                    }
                }
            }
        }

        QGCLabel {
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            text: qsTr("Equipment is saved only when you select Save. Unknown does not mean absent.")
            visible: root.selectedId !== ""
        }

        QGCLabel {
            objectName: "vehicleProfilesBackgroundUpdateNotice"
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            text: qsTr("Equipment was detected on the vehicle while you were editing. It will be added to your changes when you save.")
            visible: root.backgroundUpdate
        }

        RowLayout {
            Layout.fillWidth: true
            visible: !!root.vehicleInfo && root.vehicleInfo.profileId === root.selectedId && root.selectedId !== "" &&
                     !!root.vehicleInfo.declinedEquipment && root.vehicleInfo.declinedEquipment.length > 0
            QGCLabel {
                Layout.fillWidth: true
                wrapMode: Text.WordWrap
                text: parent.visible ? qsTr("Detected, but this profile says it is not installed: %1").arg(root.vehicleInfo.declinedEquipment.join(", ")) : ""
            }
            QGCButton {
                objectName: "vehicleProfilesAddDeclinedEquipment"
                text: qsTr("Add to Profile")
                enabled: !root.dirty
                onClicked: root.manager.addDeclinedEquipment(root.vehicle)
            }
        }

        ColumnLayout {
            Layout.fillWidth: true
            visible: root.selectedId !== ""
            spacing: ScreenTools.defaultFontPixelHeight / 2

            Repeater {
                model: [
                    { key: "cameras", label: qsTr("Camera") },
                    { key: "gimbals", label: qsTr("Gimbal") }
                ]
                RowLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCComboBox {
                        objectName: "vehicleProfiles_" + modelData.key + "Presence"
                        model: root.presenceLabels
                        currentIndex: root.presenceValues.indexOf(root.equipment[modelData.key].presence)
                        onActivated: (index) => root.setPresence(modelData.key, root.presenceValues[index])
                    }
                }
            }

            QGCLabel { text: qsTr("Cameras"); font.bold: true; visible: root.equipment.cameras && root.equipment.cameras.presence === "present" }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.cameras && root.equipment.cameras.presence === "present"
                QGCComboBox {
                    Layout.fillWidth: true
                    model: root.itemNames("cameras")
                    currentIndex: root.cameraIndex
                    onActivated: (index) => root.cameraIndex = index
                }
                QGCButton {
                    objectName: "vehicleProfilesAddCamera"
                    text: qsTr("Add")
                    onClicked: root.addItem("cameras", { id: root.uniqueId(root.equipment.cameras, "camera-") })
                }
                QGCButton {
                    text: qsTr("Remove")
                    enabled: root.cameraIndex >= 0
                    onClicked: root.removeItem("cameras", root.cameraIndex)
                }
            }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.cameras && root.equipment.cameras.presence === "present" && root.cameraIndex >= 0
                QGCLabel { text: qsTr("Use known camera") }
                QGCComboBox {
                    id: catalog
                    Layout.fillWidth: true
                    model: root.cameraCatalog
                    textRole: "canonicalName"
                    currentIndex: -1
                }
                QGCButton { text: qsTr("Apply"); enabled: catalog.currentIndex >= 0; onClicked: root.applyCatalogCamera(catalog.currentIndex) }
            }

            Repeater {
                model: [
                    { key: "label", label: qsTr("Camera label"), numeric: false },
                    { key: "make", label: qsTr("Camera brand"), numeric: false },
                    { key: "model", label: qsTr("Camera model"), numeric: false },
                    { key: "cameraType", label: qsTr("Camera type (RGB, thermal, etc.)"), numeric: false },
                    { key: "sensorWidthMm", label: qsTr("Sensor width (mm)"), numeric: true },
                    { key: "sensorHeightMm", label: qsTr("Sensor height (mm)"), numeric: true },
                    { key: "imageWidthPx", label: qsTr("Image width (px)"), numeric: true },
                    { key: "imageHeightPx", label: qsTr("Image height (px)"), numeric: true },
                    { key: "focalLengthMm", label: qsTr("Planning focal length (mm)"), numeric: true },
                    { key: "minPhotoIntervalSec", label: qsTr("Minimum photo interval (s)"), numeric: true },
                    { key: "minFocalLengthMm", label: qsTr("Minimum focal length (mm)"), numeric: true },
                    { key: "maxFocalLengthMm", label: qsTr("Maximum focal length (mm)"), numeric: true }
                ]
                RowLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    visible: root.equipment.cameras && root.equipment.cameras.presence === "present" && root.cameraIndex >= 0
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCTextField {
                        objectName: "vehicleProfilesCameraField_" + modelData.key
                        Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 20
                        numericValuesOnly: modelData.numeric
                        placeholderText: qsTr("Unknown")
                        text: root.cameraIndex >= 0 && root.equipment.cameras.items[root.cameraIndex][modelData.key] != null ?
                                  String(root.equipment.cameras.items[root.cameraIndex][modelData.key]) : ""
                        onTextEdited: root.setField("cameras", root.cameraIndex, modelData.key, text)
                    }
                }
            }
            Repeater {
                model: [
                    { key: "photoCapture", label: qsTr("Photo capture supported") },
                    { key: "distanceTrigger", label: qsTr("Distance trigger supported") },
                    { key: "variableZoom", label: qsTr("Variable zoom") }
                ]
                RowLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    visible: root.equipment.cameras && root.equipment.cameras.presence === "present" && root.cameraIndex >= 0
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCComboBox {
                        objectName: "vehicleProfilesCameraCapability_" + modelData.key
                        model: root.yesNoLabels
                        currentIndex: root.cameraIndex < 0 ? 0 : Math.max(0, root.yesNoValues.indexOf(root.equipment.cameras.items[root.cameraIndex][modelData.key]))
                        onActivated: (index) => root.setField("cameras", root.cameraIndex, modelData.key, root.yesNoValues[index])
                    }
                }
            }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.cameras && root.equipment.cameras.presence === "present" && root.cameraIndex >= 0
                QGCLabel { text: qsTr("Orientation"); Layout.fillWidth: true }
                QGCComboBox {
                    model: [qsTr("Unknown"), qsTr("Landscape"), qsTr("Portrait")]
                    currentIndex: root.cameraIndex < 0 ? 0 : Math.max(0, ["unknown", "landscape", "portrait"].indexOf(root.equipment.cameras.items[root.cameraIndex].orientation))
                    onActivated: (index) => root.setField("cameras", root.cameraIndex, "orientation", ["unknown", "landscape", "portrait"][index])
                }
            }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.cameras && root.equipment.cameras.presence === "present" && root.cameraIndex >= 0
                QGCLabel { text: qsTr("Orientation fixed"); Layout.fillWidth: true }
                QGCComboBox {
                    model: root.yesNoLabels
                    currentIndex: root.cameraIndex < 0 ? 0 : Math.max(0, root.yesNoValues.indexOf(root.equipment.cameras.items[root.cameraIndex].orientationFixed))
                    onActivated: (index) => root.setField("cameras", root.cameraIndex, "orientationFixed", root.yesNoValues[index])
                }
            }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.cameras && root.equipment.cameras.presence === "present" && root.cameraIndex >= 0 && root.equipment.gimbals.presence === "present"
                QGCLabel { text: qsTr("Mounted on gimbal"); Layout.fillWidth: true }
                QGCComboBox {
                    model: [qsTr("None / unknown")].concat(root.itemNames("gimbals"))
                    currentIndex: root.cameraGimbalIndex()
                    onActivated: (index) => root.setCameraGimbal(index)
                }
            }

            QGCLabel { text: qsTr("Gimbals"); font.bold: true; visible: root.equipment.gimbals && root.equipment.gimbals.presence === "present" }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.gimbals && root.equipment.gimbals.presence === "present"
                QGCComboBox {
                    Layout.fillWidth: true
                    model: root.itemNames("gimbals")
                    currentIndex: root.gimbalIndex
                    onActivated: (index) => root.gimbalIndex = index
                }
                QGCButton {
                    text: qsTr("Add")
                    onClicked: root.addItem("gimbals", { id: root.uniqueId(root.equipment.gimbals, "gimbal-"), cameraIds: [] })
                }
                QGCButton {
                    text: qsTr("Remove")
                    enabled: root.gimbalIndex >= 0
                    onClicked: root.removeItem("gimbals", root.gimbalIndex)
                }
            }
            Repeater {
                model: [
                    { key: "label", label: qsTr("Gimbal label"), numeric: false },
                    { key: "make", label: qsTr("Gimbal brand"), numeric: false },
                    { key: "model", label: qsTr("Gimbal model"), numeric: false },
                    { key: "pitchMinDeg", label: qsTr("Pitch minimum (degrees)"), numeric: true },
                    { key: "pitchMaxDeg", label: qsTr("Pitch maximum (degrees)"), numeric: true },
                    { key: "rollMinDeg", label: qsTr("Roll minimum (degrees)"), numeric: true },
                    { key: "rollMaxDeg", label: qsTr("Roll maximum (degrees)"), numeric: true },
                    { key: "yawMinDeg", label: qsTr("Yaw minimum (degrees)"), numeric: true },
                    { key: "yawMaxDeg", label: qsTr("Yaw maximum (degrees)"), numeric: true }
                ]
                RowLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    visible: root.equipment.gimbals && root.equipment.gimbals.presence === "present" && root.gimbalIndex >= 0
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCTextField {
                        Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 20
                        numericValuesOnly: modelData.numeric
                        placeholderText: qsTr("Unknown")
                        text: root.gimbalIndex >= 0 && root.equipment.gimbals.items[root.gimbalIndex][modelData.key] != null ?
                                  String(root.equipment.gimbals.items[root.gimbalIndex][modelData.key]) : ""
                        onTextEdited: root.setField("gimbals", root.gimbalIndex, modelData.key, text)
                    }
                }
            }
            Repeater {
                model: [
                    { key: "pitchSupported", label: qsTr("Pitch supported") },
                    { key: "rollSupported", label: qsTr("Roll supported") },
                    { key: "yawSupported", label: qsTr("Yaw supported") },
                    { key: "supportsRetract", label: qsTr("Retract supported") },
                    { key: "supportsYawLock", label: qsTr("Yaw lock supported") }
                ]
                RowLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    visible: root.equipment.gimbals && root.equipment.gimbals.presence === "present" && root.gimbalIndex >= 0
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCComboBox {
                        model: root.yesNoLabels
                        currentIndex: root.gimbalIndex < 0 ? 0 : Math.max(0, root.yesNoValues.indexOf(root.equipment.gimbals.items[root.gimbalIndex][modelData.key]))
                        onActivated: (index) => root.setField("gimbals", root.gimbalIndex, modelData.key, root.yesNoValues[index])
                    }
                }
            }
            RowLayout {
                Layout.fillWidth: true
                visible: root.equipment.gimbals && root.equipment.gimbals.presence === "present" && root.gimbalIndex >= 0
                QGCLabel { text: qsTr("Yaw frame"); Layout.fillWidth: true }
                QGCComboBox {
                    model: [qsTr("Unknown"), qsTr("Vehicle-relative"), qsTr("Earth-relative"), qsTr("Both")]
                    currentIndex: root.gimbalIndex < 0 ? 0 : Math.max(0, ["unknown", "vehicle", "earth", "both"].indexOf(root.equipment.gimbals.items[root.gimbalIndex].yawFrame))
                    onActivated: (index) => root.setField("gimbals", root.gimbalIndex, "yawFrame", ["unknown", "vehicle", "earth", "both"][index])
                }
            }

            QGCButton {
                objectName: "vehicleProfilesSave"
                text: qsTr("Save")
                enabled: root.dirty
                onClicked: root.save()
            }
        }
    }

    QGCLabel {
        Layout.fillWidth: true
        wrapMode: Text.WordWrap
        text: root.validationMessage || root.manager.errorMessage
        color: QGroundControl.globalPalette.colorRed
        visible: text.length > 0
    }
}
