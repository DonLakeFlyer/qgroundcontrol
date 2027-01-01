import QtQuick
import QtQuick.Layouts
import QtPositioning

import QGroundControl
import QGroundControl.Controls

import "TerrainStatusLogic.js" as Logic

/// Shows how close the mission gets to the ground: as the clearance along it, or as its profile over the terrain
Rectangle {
    id: root

    required property var missionController
    property real maximumHeight: Infinity

    /// Where the cursor is on the mission, invalid without one
    readonly property var cursorCoordinate: _cursor.coordinate ?? QtPositioning.coordinate()

    signal setCurrentSeqNum(int seqNum)
    signal showOnMap(var coordinate)

    readonly property var _settings: QGroundControl.settingsManager.planViewSettings
    readonly property var _units: QGroundControl.unitsConversion
    readonly property var _profile: missionController ? missionController.terrainProfile : null
    readonly property real _totalDistance: _profile ? _profile.totalDistance : 0
    readonly property bool _clearanceSupported: !!_profile && _profile.clearanceSupported
    readonly property bool _showProfile: !_clearanceSupported || _settings.terrainStatusShowProfile.rawValue
    readonly property bool _noTerrain: !!_profile && !_profile.loading && !_profile.hasTerrain && _totalDistance > 0
    readonly property real _margin: ScreenTools.defaultFontPixelWidth / 2

    readonly property real _minimumHeight: ScreenTools.defaultFontPixelHeight * 7
    /// Null shows the whole mission, however long it gets
    property var _zoomedView: null
    readonly property var _view: _zoomedView ?? { begin: 0, end: _totalDistance }
    readonly property real _viewLength: _view.end - _view.begin
    readonly property real _minimumViewLength: 50

    property real _cursorDistance: NaN
    readonly property var _cursor: _profile && !isNaN(_cursorDistance) ? _cursorAt(_profile.totalDistance) : ({})

    // Meters per axis unit: the long units once the mission is long enough for them
    readonly property bool _metric: _units.appSettingsHorizontalDistanceUnitsString === "m"
    readonly property real _longUnitMeters: _metric ? 1000 : 1609.344
    readonly property bool _longUnits: _totalDistance > _longUnitMeters * 2
    readonly property real _distanceUnitMeters: _longUnits ? _longUnitMeters : 1 / _units.metersToAppSettingsHorizontalDistanceUnits(1)
    readonly property string _distanceUnit: _longUnits ? (_metric ? qsTr("km") : qsTr("mi")) : _units.appSettingsHorizontalDistanceUnitsString
    readonly property string _heightUnit: _units.appSettingsVerticalDistanceUnitsString
    readonly property real _heightUnitMeters: _heightUnit !== "" ? 1 / _units.metersToAppSettingsVerticalDistanceUnits(1) : 1

    readonly property var _distanceValues: Logic.axisValues(_view.begin / _distanceUnitMeters, _view.end / _distanceUnitMeters,
                                                            Math.floor(chart.width / (ScreenTools.defaultFontPixelWidth * 10)))
    readonly property var _heightValues: Logic.axisValues(chart.minimumValue / _heightUnitMeters, chart.maximumValue / _heightUnitMeters,
                                                          Math.max(2, Math.floor(chart.height / (ScreenTools.defaultFontPixelHeight * 1.3))))

    // totalDistance is only passed to have the cursor follow changes of the profile
    function _cursorAt(totalDistance) {
        return _cursorDistance <= totalDistance ? _profile.at(_cursorDistance) : {}
    }

    function _axisText(value, values, unit) {
        const step = values.length > 1 ? values[1] - values[0] : 1
        const text = value.toFixed(Math.max(0, -Math.floor(Math.log10(step) + 1e-9)))
        return value === values[values.length - 1] ? text + " " + unit : text
    }

    function _distanceAt(x) {
        return _view.begin + (x / chart.width * _viewLength)
    }

    function _xOf(distance) {
        return _viewLength > 0 ? (distance - _view.begin) / _viewLength * chart.width : 0
    }

    function _setView(view) {
        _zoomedView = _totalDistance > 0 && (view.end - view.begin) < _totalDistance * 0.999 ? view : null
    }

    function _moveView(offset) {
        _setView(Logic.movedView(_view, _totalDistance, offset))
    }

    function _zoomView(factor, x) {
        _setView(Logic.zoomedView(_view, _totalDistance, factor, _distanceAt(x), _minimumViewLength))
    }

    function _selectNearest(x) {
        const index = Logic.nearestWaypoint(waypointRow.waypoints, _distanceAt(x))
        if (index >= 0) {
            setCurrentSeqNum(waypointRow.waypoints[index].sequenceNumber)
        }
    }

    function _setCursor(x) {
        _cursorDistance = _totalDistance > 0 ? Math.max(0, Math.min(_distanceAt(x), _totalDistance)) : NaN
    }

    function _showDistance(distance) {
        _setView(Logic.viewShowing(_view, _totalDistance, distance))
    }

    function _showPlace(distance) {
        _showDistance(distance)
        _cursorDistance = distance
        if (cursorCoordinate.isValid) {
            showOnMap(cursorCoordinate)
        }
    }

    function _heightText(meters) {
        return isNaN(meters) ? qsTr("unknown") : _units.metersToAppSettingsVerticalDistanceUnitsString(meters, 0)
    }

    function _clearanceText(clearance) {
        if (isNaN(clearance)) {
            return qsTr("Clearance unknown")
        }
        const height = Math.abs(Logic.roundedClearance(_units.metersToAppSettingsVerticalDistanceUnits(clearance))) + " " + _units.appSettingsVerticalDistanceUnitsString
        return clearance >= 0 ? qsTr("%1 above ground").arg(height) : qsTr("%1 below ground").arg(height)
    }

    function _setHeight(height) {
        _settings.terrainStatusHeight.rawValue = Math.max(_minimumHeight, Math.min(height, maximumHeight)) / ScreenTools.defaultFontPixelHeight
    }

    implicitHeight: Math.max(_minimumHeight, Math.min(_settings.terrainStatusHeight.rawValue * ScreenTools.defaultFontPixelHeight, maximumHeight))
    radius: ScreenTools.defaultFontPixelWidth * 0.5
    color: Qt.alpha(qgcPal.window, 0.8)

    on_TotalDistanceChanged: {
        if (_zoomedView) {
            _setView(Logic.movedView(_zoomedView, _totalDistance, 0))
        }
    }

    onVisibleChanged: {
        if (!visible) {
            _cursorDistance = NaN
        }
    }

    QGCPalette { id: qgcPal }

    // Keeps clicks off the map below
    DeadMouseArea { anchors.fill: parent }

    // Dragging the top edge changes the height. Inside the panel, which gets no presses beyond its edge.
    Item {
        id: resizeHandle
        objectName: "terrainStatus_resizeHandle"
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        height: ScreenTools.defaultFontPixelHeight * (ScreenTools.isMobile ? 0.75 : 0.5)

        Rectangle {
            anchors.centerIn: parent
            width: ScreenTools.defaultFontPixelWidth * 5
            height: ScreenTools.defaultFontPixelHeight * 0.15
            radius: height / 2
            color: qgcPal.textSecondary
        }

        MouseArea {
            anchors.fill: parent
            cursorShape: Qt.SplitVCursor
            preventStealing: true

            property real _pressY: 0
            property real _heightAtPress: 0

            // In the scene, where the panel's growing doesn't move the pointer
            function _sceneY(mouse) {
                return mapToItem(null, mouse.x, mouse.y).y
            }

            onPressed: (mouse) => {
                _pressY = _sceneY(mouse)
                _heightAtPress = root.height
            }
            onPositionChanged: (mouse) => root._setHeight(_heightAtPress - (_sceneY(mouse) - _pressY))
        }
    }

    RowLayout {
        id: headerRow
        anchors.top: resizeHandle.bottom
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.leftMargin: root._margin * 2
        anchors.rightMargin: root._margin
        height: viewBar.implicitHeight
        spacing: root._margin * 2

        TerrainStatusHeadline {
            objectName: "terrainStatus_headline"
            Layout.fillWidth: true
            terrainProfile: root._profile
            onPlaceClicked: (distance) => root._showPlace(distance)
        }

        PlanPanelIconButton {
            objectName: "terrainStatus_fitButton"
            Layout.preferredHeight: headerRow.height
            Layout.preferredWidth: headerRow.height
            padding: height * 0.2
            iconSource: "/InstrumentValueIcons/screen-full.svg"
            accessibleName: qsTr("Show whole mission")
            visible: !!root._zoomedView
            onClicked: root._zoomedView = null
        }

        QGCRadioButtonBar {
            id: viewBar
            objectName: "terrainStatus_viewBar"
            small: true
            visible: root._clearanceSupported
            model: [qsTr("Clearance"), qsTr("Profile")]
            currentIndex: root._showProfile ? 1 : 0
            onActivated: (index) => root._settings.terrainStatusShowProfile.rawValue = index === 1
        }
    }

    Item {
        id: heightAxis
        anchors.top: chart.top
        anchors.bottom: chart.bottom
        anchors.left: parent.left
        width: ScreenTools.defaultFontPixelWidth * 7

        Repeater {
            model: root._heightValues

            QGCLabel {
                required property real modelData

                anchors.right: parent.right
                anchors.rightMargin: root._margin
                y: ((chart.maximumValue - (modelData * root._heightUnitMeters)) / (chart.maximumValue - chart.minimumValue) * heightAxis.height) - (height / 2)
                font.pointSize: ScreenTools.smallFontPointSize
                color: qgcPal.textSecondary
                text: root._axisText(modelData, root._heightValues, root._heightUnit)
            }
        }
    }

    TerrainProfileChart {
        id: chart
        objectName: "terrainStatus_chart"
        anchors.top: headerRow.bottom
        anchors.bottom: waypointRow.top
        anchors.left: heightAxis.right
        anchors.right: parent.right
        anchors.topMargin: ScreenTools.defaultFontPixelHeight * 0.3
        anchors.rightMargin: ScreenTools.defaultFontPixelWidth * 2
        visible: !noTerrainLabel.visible
        terrainProfile: root._profile
        showAltitudes: root._showProfile
        // Hugs the ground too closely to tell the two apart in a low profile
        showMinimumLine: !root._showProfile || root.height > root._minimumHeight * 1.5
        viewBegin: root._view.begin
        viewEnd: root._view.end
        gridValues: root._heightValues.map(value => value * root._heightUnitMeters)
        pathColor: qgcPal.accent
        uncheckedColor: qgcPal.terrainClearanceUnchecked
        lowColor: qgcPal.terrainClearanceLow
        hitColor: qgcPal.terrainClearanceHit
        groundColor: qgcPal.terrainClearanceGround
        gridColor: Qt.alpha(qgcPal.textPrimary, 0.15)
        minimumLineColor: qgcPal.textSecondary
        lineWidth: Math.max(1.5, ScreenTools.defaultFontPixelHeight / 8)

        // Where surveys and other patterns begin and end
        Repeater {
            model: waypointRow.waypoints.filter(waypoint => waypoint.patternName !== "").reduce((edges, waypoint) => edges.concat(waypoint.begin, waypoint.end), [])

            Rectangle {
                required property real modelData

                x: root._xOf(modelData) - (width / 2)
                width: 1
                height: chart.height
                color: Qt.alpha(qgcPal.textPrimary, 0.5)
                visible: modelData >= root._view.begin && modelData <= root._view.end
            }
        }

        Rectangle {
            id: cursorLine
            x: root._xOf(root._cursorDistance) - (width / 2)
            width: 1
            height: parent.height
            color: qgcPal.textPrimary
            visible: root._cursorDistance >= root._view.begin && root._cursorDistance <= root._view.end && !!root._cursor.coordinate
        }

        Rectangle {
            objectName: "terrainStatus_cursor"
            // On the side of the line which has more room
            x: cursorLine.x > parent.width / 2 ? cursorLine.x - width - root._margin : cursorLine.x + root._margin
            y: root._margin
            width: cursorText.width + (root._margin * 2)
            height: cursorText.height + root._margin
            radius: ScreenTools.defaultBorderRadius
            color: qgcPal.windowPanel
            border.color: qgcPal.borderSubtle
            visible: cursorLine.visible

            QGCLabel {
                id: cursorText
                objectName: "terrainStatus_cursorText"
                anchors.centerIn: parent
                font.pointSize: ScreenTools.smallFontPointSize
                text: {
                    if (!root._cursor.coordinate) {
                        return ""
                    }
                    const lines = [qsTr("%1 along the path").arg((root._cursorDistance / root._distanceUnitMeters).toFixed(root._longUnits ? 2 : 0)
                                                                 + " " + root._distanceUnit)]
                    if (root._clearanceSupported) {
                        lines.unshift(root._clearanceText(root._cursor.clearance))
                    }
                    lines.push(qsTr("Path %1, ground %2 AMSL").arg(root._heightText(root._cursor.flightAlt)).arg(root._heightText(root._cursor.terrainAlt)))
                    return lines.join("\n")
                }
            }
        }

        // Not left to the mouse area, which gets no hover through the touch area over it
        HoverHandler {
            acceptedDevices: PointerDevice.Mouse | PointerDevice.TouchPad | PointerDevice.Stylus
            onPointChanged: {
                if (hovered) {
                    root._setCursor(point.position.x)
                }
            }
            onHoveredChanged: {
                if (!hovered) {
                    root._cursorDistance = NaN
                }
            }
        }

        // The areas below take a press as it begins. A DragHandler only takes it once it has moved, and by then the map's
        // may have it.

        // A drag moves a zoomed chart, a click selects
        MouseArea {
            anchors.fill: parent
            preventStealing: true

            property real _pressX: 0
            property real _beginAtPress: 0
            property bool _dragging: false

            onPressed: (mouse) => {
                _pressX = mouse.x
                _beginAtPress = root._view.begin
                _dragging = false
            }
            onPositionChanged: (mouse) => {
                if (Math.abs(mouse.x - _pressX) >= Qt.styleHints.startDragDistance) {
                    _dragging = true
                }
                if (_dragging) {
                    const begin = _beginAtPress - ((mouse.x - _pressX) / width * root._viewLength)
                    root._moveView(begin - root._view.begin)
                }
                root._setCursor(mouse.x)
            }
            onClicked: (mouse) => {
                if (!_dragging) {
                    root._selectNearest(mouse.x)
                }
            }
        }

        // The cursor follows one finger, two of them zoom and move, a tap selects
        MultiPointTouchArea {
            anchors.fill: parent
            mouseEnabled: false
            maximumTouchPoints: 2
            touchPoints: [
                TouchPoint { id: touch1 },
                TouchPoint { id: touch2 }
            ]

            property bool _pinched: false   // Until both fingers are up, so that lifting one doesn't move the cursor
            property bool _moved: false
            property real _lastSpread: 0
            property real _lastX: 0

            onPressed: {
                if (touch1.pressed && touch2.pressed) {
                    _pinched = true
                    _lastSpread = Math.abs(touch2.x - touch1.x)
                    _lastX = (touch1.x + touch2.x) / 2
                } else {
                    _pinched = false
                    _moved = false
                }
            }
            onUpdated: {
                if (touch1.pressed && touch2.pressed) {
                    const spread = Math.abs(touch2.x - touch1.x)
                    const x = (touch1.x + touch2.x) / 2
                    root._moveView((_lastX - x) / width * root._viewLength)
                    if (_lastSpread > 0 && spread > 0) {
                        root._zoomView(spread / _lastSpread, x)
                    }
                    _lastSpread = spread
                    _lastX = x
                } else if (!_pinched) {
                    const finger = touch1.pressed ? touch1 : touch2
                    _moved = _moved || Math.abs(finger.x - finger.startX) >= Qt.styleHints.startDragDistance
                    if (_moved) {
                        root._setCursor(finger.x)
                    }
                }
            }
            onReleased: (points) => {
                if (!_pinched && !_moved) {
                    root._setCursor(points[0].x)
                    root._selectNearest(points[0].x)
                }
            }
        }

        // The pinch of a trackpad
        PinchHandler {
            target: null
            acceptedDevices: PointerDevice.Mouse | PointerDevice.TouchPad
            onScaleChanged: (delta) => root._zoomView(delta, centroid.position.x)
        }

        WheelHandler {
            acceptedDevices: PointerDevice.Mouse | PointerDevice.TouchPad
            onWheel: (event) => {
                if (event.angleDelta.x !== 0 && Math.abs(event.angleDelta.x) > Math.abs(event.angleDelta.y)) {
                    root._moveView(-event.angleDelta.x / 8 / chart.width * root._viewLength)
                } else {
                    root._zoomView(Math.pow(1.2, event.angleDelta.y / 120), event.x)
                }
            }
        }
    }

    QGCLabel {
        id: noTerrainLabel
        objectName: "terrainStatus_noTerrain"
        anchors.centerIn: chart
        text: qsTr("No terrain data, so the clearance is unknown")
        visible: root._noTerrain && !root._showProfile
    }

    TerrainStatusWaypointRow {
        id: waypointRow
        objectName: "terrainStatus_waypointRow"
        anchors.left: chart.left
        anchors.right: chart.right
        anchors.bottom: distanceAxis.top
        waypoints: root._profile ? root._profile.waypoints : []
        currentSequenceNumber: root.missionController ? root.missionController.currentPlanViewSeqNum : -1
        viewBegin: root._view.begin
        viewEnd: root._view.end
        onWaypointClicked: (sequenceNumber) => root.setCurrentSeqNum(sequenceNumber)
    }

    Item {
        id: distanceAxis
        anchors.left: chart.left
        anchors.right: chart.right
        anchors.bottom: parent.bottom
        height: ScreenTools.smallFontPixelHeight

        Repeater {
            model: root._distanceValues

            QGCLabel {
                required property real modelData

                x: Math.max(-heightAxis.width, Math.min(root._xOf(modelData * root._distanceUnitMeters) - (width / 2), root.width - heightAxis.width - width))
                font.pointSize: ScreenTools.smallFontPointSize
                color: qgcPal.textSecondary
                text: root._axisText(modelData, root._distanceValues, root._distanceUnit)
            }
        }
    }

    Connections {
        target: root.missionController

        function onPlanViewStateChanged() {
            const current = root._profile ? root._profile.waypoints.find(waypoint => waypoint.sequenceNumber === root.missionController.currentPlanViewSeqNum) : undefined
            if (root._zoomedView && current) {
                root._showDistance(current.begin)
            }
        }
    }
}
