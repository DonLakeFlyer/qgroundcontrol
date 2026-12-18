import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls
import QGroundControl.FactControls

SettingsPage {
    id: root
    objectName: "settingsPage_VehicleProfiles"

    readonly property var manager: QGroundControl.multiVehicleManager.vehicleProfileManager
    readonly property var vehicle: QGroundControl.multiVehicleManager.activeVehicle
    readonly property var presenceValues: ["unknown", "present", "absent"]
    readonly property var presenceLabels: [qsTr("Unknown"), qsTr("Installed"), qsTr("Not installed")]
    readonly property var yesNoValues: ["unknown", "yes", "no"]
    readonly property var yesNoLabels: [qsTr("Unknown"), qsTr("Yes"), qsTr("No")]
    readonly property bool dirty: equipment.dirty || editPending
    readonly property var gimbals: equipment.gimbals
    // count re-evaluates the binding when cameras are added or removed; get() alone is not tracked
    readonly property var camera: cameraIndex >= 0 && cameraIndex < equipment.cameras.count ? equipment.cameras.get(cameraIndex) : null

    property string selectedId: ""
    property bool editPending: false   // Text was typed in a camera field that has not been committed to its Fact
    property var baseEquipment: savedEquipment("")   // The saved equipment the edits started from
    property bool backgroundUpdate: false   // Equipment was detected while there were unsaved edits
    property var vehicleInfo: null
    property int cameraIndex: -1
    property int gimbalIndex: -1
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
        equipment.load(savedEquipment(selectedId))
        baseEquipment = savedEquipment(selectedId)
        const cameraCount = equipment.cameras.count
        const gimbalCount = gimbals.items.length
        cameraIndex = keepSelection && cameraIndex >= 0 && cameraIndex < cameraCount ? cameraIndex : (cameraCount ? 0 : -1)
        gimbalIndex = keepSelection && gimbalIndex >= 0 && gimbalIndex < gimbalCount ? gimbalIndex : (gimbalCount ? 0 : -1)
        editPending = false
        backgroundUpdate = false
        validationMessage = ""
    }

    function setGimbals(change) {
        const copy = JSON.parse(JSON.stringify(gimbals))
        change(copy)
        equipment.gimbals = copy
    }

    function uniqueGimbalId() {
        let number = 1
        while (gimbals.items.some(item => item.id === "gimbal-" + number)) {
            ++number
        }
        return "gimbal-" + number
    }

    function addGimbal(item) {
        setGimbals(copy => {
            copy.presence = "present"
            copy.items.push(item)
        })
        gimbalIndex = gimbals.items.length - 1
    }

    function removeGimbal(index) {
        if (index >= 0) {
            setGimbals(copy => copy.items.splice(index, 1))
            gimbalIndex = Math.min(index, gimbals.items.length - 1)
        }
    }

    function setGimbalField(index, key, value) {
        if (index >= 0) {
            setGimbals(copy => copy.items[index][key] = value)
        }
    }

    function cameraNames() {
        const names = []
        for (let i = 0; i < equipment.cameras.count; ++i) {
            names.push(equipment.cameras.get(i).displayName)
        }
        return names
    }

    function gimbalNames() {
        return gimbals.items.map(item => item.label || item.model || item.id)
    }

    function cameraGimbalIndex() {
        if (!camera) {
            return 0
        }
        return gimbals.items.findIndex(gimbal => (gimbal.cameraIds || []).includes(camera.id)) + 1
    }

    function setCameraGimbal(index) {
        const id = camera.id
        setGimbals(copy => {
            for (let i = 0; i < copy.items.length; ++i) {
                const gimbal = copy.items[i]
                gimbal.cameraIds = (gimbal.cameraIds || []).filter(cameraId => cameraId !== id)
                if (i === index - 1) {
                    gimbal.cameraIds.push(id)
                }
            }
        })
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

    function save() {
        if (globals.validationErrorCount > 0) {
            validationMessage = qsTr("Correct the invalid values before saving.")
            return
        }
        const cameraError = equipment.cameraValidationError()
        if (cameraError !== "") {
            validationMessage = cameraError
            return
        }
        const copy = JSON.parse(JSON.stringify(equipment.toVariantMap()))
        addBackgroundAdditions(copy)
        const gimbalFields = ["pitchMinDeg", "pitchMaxDeg", "rollMinDeg", "rollMaxDeg", "yawMinDeg", "yawMaxDeg"]
        for (const item of copy.gimbals.items) {
            for (const key of gimbalFields) {
                if (item[key] === undefined || item[key] === null || item[key] === "") {
                    item[key] = null
                    continue
                }
                const value = Number(item[key])
                if (!Number.isFinite(value)) {
                    validationMessage = qsTr("Enter valid gimbal angles.")
                    return
                }
                item[key] = value
            }
            for (const axis of ["pitch", "roll", "yaw"]) {
                const min = item[axis + "MinDeg"]
                const max = item[axis + "MaxDeg"]
                if (min !== null && max !== null && min > max) {
                    validationMessage = qsTr("A gimbal axis minimum cannot exceed its maximum.")
                    return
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

    VehicleProfileEquipment {
        id: equipment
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

            RowLayout {
                Layout.fillWidth: true
                QGCLabel { text: qsTr("Camera"); Layout.fillWidth: true }
                QGCComboBox {
                    objectName: "vehicleProfiles_camerasPresence"
                    model: root.presenceLabels
                    currentIndex: root.presenceValues.indexOf(equipment.cameraPresence)
                    onActivated: (index) => equipment.cameraPresence = root.presenceValues[index]
                }
            }
            RowLayout {
                Layout.fillWidth: true
                QGCLabel { text: qsTr("Gimbal"); Layout.fillWidth: true }
                QGCComboBox {
                    objectName: "vehicleProfiles_gimbalsPresence"
                    model: root.presenceLabels
                    currentIndex: root.presenceValues.indexOf(root.gimbals.presence)
                    onActivated: (index) => root.setGimbals(copy => copy.presence = root.presenceValues[index])
                }
            }

            ColumnLayout {
                Layout.fillWidth: true
                visible: equipment.cameraPresence === "present"
                spacing: ScreenTools.defaultFontPixelHeight / 2

                QGCLabel { text: qsTr("Cameras"); font.bold: true }
                RowLayout {
                    Layout.fillWidth: true
                    QGCComboBox {
                        Layout.fillWidth: true
                        model: root.cameraNames()
                        currentIndex: root.cameraIndex
                        onActivated: (index) => root.cameraIndex = index
                    }
                    QGCButton {
                        objectName: "vehicleProfilesAddCamera"
                        text: qsTr("Add")
                        onClicked: root.cameraIndex = equipment.addCamera()
                    }
                    QGCButton {
                        text: qsTr("Remove")
                        enabled: !!root.camera
                        onClicked: {
                            const index = root.cameraIndex
                            equipment.removeCamera(index)
                            root.cameraIndex = Math.min(index, equipment.cameras.count - 1)
                        }
                    }
                }

                ColumnLayout {
                    Layout.fillWidth: true
                    visible: !!root.camera
                    spacing: ScreenTools.defaultFontPixelHeight / 2

                    RowLayout {
                        Layout.fillWidth: true
                        QGCLabel { text: qsTr("Use known camera") }
                        QGCComboBox {
                            id: catalog
                            objectName: "vehicleProfilesKnownCamera"
                            Layout.fillWidth: true
                            model: equipment.knownCameraNames
                            currentIndex: -1
                        }
                        QGCButton {
                            objectName: "vehicleProfilesApplyKnownCamera"
                            text: qsTr("Apply")
                            enabled: catalog.currentIndex >= 0
                            onClicked: equipment.applyKnownCamera(root.cameraIndex, catalog.currentIndex)
                        }
                    }

                    Repeater {
                        model: ["label", "brand", "model", "cameraType", "sensorWidth", "sensorHeight", "imageWidth",
                                "imageHeight", "focalLength", "minPhotoInterval", "minFocalLength", "maxFocalLength"]
                        RowLayout {
                            required property string modelData
                            readonly property var fact: root.camera ? root.camera[modelData] : null
                            Layout.fillWidth: true
                            visible: !!fact
                            QGCLabel { text: fact ? fact.shortDescription : ""; Layout.fillWidth: true }
                            FactTextField {
                                objectName: "vehicleProfilesCameraField_" + modelData
                                Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 20
                                fact: parent.fact
                                onTextEdited: root.editPending = true
                                // Deferred so dirty stays true until the Fact has the value; Save is disabled when not dirty
                                onEditingFinished: Qt.callLater(() => root.editPending = false)
                                onFactChanged: clearValidationError()
                            }
                            QGCButton {
                                text: qsTr("Clear")
                                visible: !!parent.fact && !parent.fact.typeIsString
                                enabled: visible && !isNaN(parent.fact.rawValue)
                                onClicked: parent.fact.rawValue = NaN
                            }
                        }
                    }
                    Repeater {
                        model: ["photoCapture", "distanceTrigger", "variableZoom", "orientation", "orientationFixed"]
                        RowLayout {
                            required property string modelData
                            readonly property var fact: root.camera ? root.camera[modelData] : null
                            Layout.fillWidth: true
                            visible: !!fact
                            QGCLabel { text: fact ? fact.shortDescription : ""; Layout.fillWidth: true }
                            FactComboBox {
                                objectName: "vehicleProfilesCameraCapability_" + modelData
                                fact: parent.fact
                                indexModel: false
                            }
                        }
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        visible: root.gimbals.presence === "present"
                        QGCLabel { text: qsTr("Mounted on gimbal"); Layout.fillWidth: true }
                        QGCComboBox {
                            model: [qsTr("None / unknown")].concat(root.gimbalNames())
                            currentIndex: root.cameraGimbalIndex()
                            onActivated: (index) => root.setCameraGimbal(index)
                        }
                    }
                }
            }

            QGCLabel { text: qsTr("Gimbals"); font.bold: true; visible: root.gimbals.presence === "present" }
            RowLayout {
                Layout.fillWidth: true
                visible: root.gimbals.presence === "present"
                QGCComboBox {
                    Layout.fillWidth: true
                    model: root.gimbalNames()
                    currentIndex: root.gimbalIndex
                    onActivated: (index) => root.gimbalIndex = index
                }
                QGCButton {
                    text: qsTr("Add")
                    onClicked: root.addGimbal({ id: root.uniqueGimbalId(), cameraIds: [] })
                }
                QGCButton {
                    text: qsTr("Remove")
                    enabled: root.gimbalIndex >= 0
                    onClicked: root.removeGimbal(root.gimbalIndex)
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
                    visible: root.gimbals.presence === "present" && root.gimbalIndex >= 0
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCTextField {
                        Layout.preferredWidth: ScreenTools.defaultFontPixelWidth * 20
                        numericValuesOnly: modelData.numeric
                        placeholderText: qsTr("Unknown")
                        text: root.gimbalIndex >= 0 && root.gimbals.items[root.gimbalIndex][modelData.key] != null ?
                                  String(root.gimbals.items[root.gimbalIndex][modelData.key]) : ""
                        onTextEdited: root.setGimbalField(root.gimbalIndex, modelData.key, text)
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
                    visible: root.gimbals.presence === "present" && root.gimbalIndex >= 0
                    QGCLabel { text: modelData.label; Layout.fillWidth: true }
                    QGCComboBox {
                        model: root.yesNoLabels
                        currentIndex: root.gimbalIndex < 0 ? 0 : Math.max(0, root.yesNoValues.indexOf(root.gimbals.items[root.gimbalIndex][modelData.key]))
                        onActivated: (index) => root.setGimbalField(root.gimbalIndex, modelData.key, root.yesNoValues[index])
                    }
                }
            }
            RowLayout {
                Layout.fillWidth: true
                visible: root.gimbals.presence === "present" && root.gimbalIndex >= 0
                QGCLabel { text: qsTr("Yaw frame"); Layout.fillWidth: true }
                QGCComboBox {
                    model: [qsTr("Unknown"), qsTr("Vehicle-relative"), qsTr("Earth-relative"), qsTr("Both")]
                    currentIndex: root.gimbalIndex < 0 ? 0 : Math.max(0, ["unknown", "vehicle", "earth", "both"].indexOf(root.gimbals.items[root.gimbalIndex].yawFrame))
                    onActivated: (index) => root.setGimbalField(root.gimbalIndex, "yawFrame", ["unknown", "vehicle", "earth", "both"][index])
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
