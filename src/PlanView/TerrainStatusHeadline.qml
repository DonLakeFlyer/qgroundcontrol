import QtQuick

import QGroundControl
import QGroundControl.Controls

import "TerrainStatusLogic.js" as Logic

/// What the terrain profile found, in one line: hits first, then low places, then missing terrain. Clicking a part goes
/// to its places one after the other, the worst one first.
Item {
    id: root

    property var terrainProfile: null

    /// Show the place at distance (meters) into the mission
    signal placeClicked(real distance)

    readonly property var _units: QGroundControl.unitsConversion
    readonly property real _spacing: ScreenTools.defaultFontPixelWidth * 2
    readonly property real _iconSize: ScreenTools.defaultFontPixelHeight * 0.85
    readonly property real _iconSpacing: ScreenTools.defaultFontPixelWidth / 2

    readonly property var _parts: {
        const profile = root.terrainProfile
        if (!profile || !profile.clearanceSupported || !(profile.totalDistance > 0)) {
            return []
        }
        if (profile.loading) {
            return [_part("loading", qsTr("Loading terrain data"), qsTr("Loading"), [])]
        }
        const hits = profile.places.filter(place => place.hit)
        const lows = profile.places.filter(place => !place.hit)
        const distances = (places) => places.map(place => place.lowestDistance)
        const parts = []
        if (hits.length > 0) {
            const depth = _heightText(hits[0].lowest)
            parts.push(_part("hit", hits.length === 1 ? qsTr("Hits terrain %1, %2 below ground").arg(hits[0].location).arg(depth)
                                                      : qsTr("Hits terrain in %1 places, worst %2, %3 below ground").arg(hits.length).arg(hits[0].location).arg(depth),
                             qsTr("Hits terrain %1").arg(hits[0].location), distances(hits)))
        }
        if (lows.length > 0) {
            const minimum = _heightText(profile.minimumClearance)
            const lowest = _heightText(lows[0].lowest)
            let text
            if (hits.length > 0) {
                text = lows.length === 1 ? qsTr("Under %1 in 1 more place, %2").arg(minimum).arg(lowest)
                                         : qsTr("Under %1 in %2 more places, lowest %3").arg(minimum).arg(lows.length).arg(lowest)
            } else {
                text = lows.length === 1 ? qsTr("Under %1 %2, lowest %3").arg(minimum).arg(lows[0].location).arg(lowest)
                                         : qsTr("Under %1 in %2 places, lowest %3 %4").arg(minimum).arg(lows.length).arg(lowest).arg(lows[0].location)
            }
            parts.push(_part("low", text, qsTr("%1 low").arg(lows.length), distances(lows)))
        }
        if (parts.length === 0 && profile.lowest.location) {
            const lowest = qsTr("lowest %1 %2").arg(_heightText(profile.lowest.lowest)).arg(profile.lowest.location)
            // Unknown is never called clear
            parts.push(profile.missingDistance > 0
                       ? _part("info", qsTr("Known terrain: %1").arg(lowest), _heightText(profile.lowest.lowest), [profile.lowest.lowestDistance])
                       : _part("clear", qsTr("Clear, %1").arg(lowest), qsTr("Clear"), [profile.lowest.lowestDistance]))
        }
        if (profile.missingDistance > 0) {
            const missing = _distanceText(profile.missingDistance)
            parts.push(_part("missing", profile.hasTerrain ? qsTr("Terrain missing for %1").arg(missing) : qsTr("No terrain data"),
                             qsTr("%1 missing").arg(missing), profile.missing.map(range => (range.begin + range.end) / 2)))
        }
        return parts
    }

    readonly property var _layout: Logic.headlineLayout(
                                       _parts.map(part => ({ fullWidth: _partWidth(part, part.fullText), shortWidth: _partWidth(part, part.shortText) })),
                                       _spacing, width)

    function _distanceText(meters) {
        const distance = _units.metersToAppSettingsHorizontalDistanceUnits(meters)
        if (_units.appSettingsHorizontalDistanceUnitsString === "m" && distance >= 100) {
            return qsTr("%1 km").arg((distance / 1000).toFixed(1))
        }
        return distance.toFixed(0) + " " + _units.appSettingsHorizontalDistanceUnitsString
    }

    function _part(kind, fullText, shortText, distances) {
        return { kind: kind, fullText: fullText, shortText: shortText, distances: distances }
    }

    function _hasIcon(part) {
        return part.kind === "hit" || part.kind === "low"
    }

    function _partWidth(part, text) {
        return Math.ceil(metrics.advanceWidth(text)) + (_hasIcon(part) ? _iconSize + _iconSpacing : 0)
    }

    // Height above ground, or depth below it
    function _heightText(clearance) {
        return Math.abs(Logic.roundedClearance(_units.metersToAppSettingsVerticalDistanceUnits(clearance))) + " " + _units.appSettingsVerticalDistanceUnitsString
    }

    implicitHeight: ScreenTools.defaultFontPixelHeight

    QGCPalette { id: qgcPal }

    FontMetrics {
        id: metrics
        font.family: ScreenTools.normalFontFamily
        font.pointSize: ScreenTools.defaultFontPointSize
    }

    Row {
        anchors.fill: parent
        spacing: root._spacing

        Repeater {
            model: root._parts

            Item {
                id: partItem

                required property int index
                required property var modelData
                readonly property bool hasIcon: root._hasIcon(modelData)
                readonly property string layoutState: root._layout[index] ?? Logic.HeadlineHidden
                property int _nextPlace: 0

                objectName: "terrainStatus_headline_" + modelData.kind
                visible: layoutState !== Logic.HeadlineHidden
                width: Math.min(partLabel.x + partLabel.implicitWidth, root.width)
                height: parent.height

                // The meaning is in the words too, never only in the color
                Canvas {
                    id: icon
                    width: root._iconSize
                    height: width
                    anchors.verticalCenter: parent.verticalCenter
                    visible: partItem.hasIcon

                    property color fillColor: partItem.modelData.kind === "hit" ? qgcPal.terrainClearanceHit : qgcPal.terrainClearanceLow

                    onFillColorChanged: requestPaint()
                    onPaint: {
                        const context = getContext("2d")
                        context.reset()
                        context.fillStyle = fillColor
                        context.beginPath()
                        context.moveTo(width / 2, height * 0.08)
                        context.lineTo(width, height * 0.95)
                        context.lineTo(0, height * 0.95)
                        context.closePath()
                        context.fill()
                        context.fillStyle = "white"
                        context.fillRect(width * 0.45, height * 0.36, width * 0.1, height * 0.3)
                        context.fillRect(width * 0.45, height * 0.74, width * 0.1, height * 0.1)
                    }
                }

                QGCLabel {
                    id: partLabel
                    objectName: "terrainStatus_headlineText_" + partItem.modelData.kind
                    x: partItem.hasIcon ? icon.width + root._iconSpacing : 0
                    width: Math.min(implicitWidth, root.width - x)
                    anchors.verticalCenter: parent.verticalCenter
                    elide: Text.ElideRight
                    font.underline: partMouseArea.containsMouse
                    text: partItem.layoutState === Logic.HeadlineShort ? partItem.modelData.shortText : partItem.modelData.fullText
                }

                QGCMouseArea {
                    id: partMouseArea
                    anchors.fill: parent
                    enabled: partItem.modelData.distances.length > 0
                    hoverEnabled: !ScreenTools.isMobile
                    onClicked: {
                        const distances = partItem.modelData.distances
                        root.placeClicked(distances[partItem._nextPlace % distances.length])
                        partItem._nextPlace++
                    }
                }
            }
        }
    }
}
