pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
import "../common" as TX

ColumnLayout {
    id: panel
    Material.theme: Material.Dark
    clip: true
    spacing: 12
    readonly property var scanState: backend.txController.state

    component ScanBound: SpinBox {
        required property int bound
        objectName: "radarScanBound" + bound
        from: -90
        to: 90
        editable: true
        value: panel.scanState.scan_bounds[bound]
        onValueModified: backend.txController.setScanBound(bound, value)
    }

    Label { text: "Transmission setup"; font.pixelSize: 22; font.bold: true }
    Label {
        Layout.fillWidth: true
        wrapMode: Text.WordWrap
        text: "Settings update running TX immediately. Sensor assignments are staged until Apply roles / Start TX or Sync + Calibration."
    }
    RowLayout {
        Button {
            text: "Apply roles / Start TX"
            enabled: !backend.initializing && !backend.txBusy
            onClicked: backend.startTx()
        }
        Button {
            text: "Stop TX"
            enabled: !backend.initializing && !backend.txBusy
            onClicked: backend.stopTx()
        }
        BusyIndicator { running: backend.txBusy; visible: running; Layout.preferredWidth: 36; Layout.preferredHeight: 36 }
        Label { text: backend.txActive ? "Transmitting" : "TX inactive" }
    }
    Label {
        objectName: "txStatusLabel"
        text: backend.txStatus
        Layout.fillWidth: true
        wrapMode: Text.WordWrap
    }
    Button {
        text: "Sync + Calibration"
        Layout.fillWidth: true
        enabled: !backend.initializing && !backend.txBusy
        onClicked: backend.txController.calibrate()
    }
    RowLayout {
        Button {
            text: "Calibrate TX"
            enabled: !backend.initializing && !backend.txBusy && backend.txSettings.tx_sensors.length > 0
            onClicked: backend.txController.calibrateGroup("tx")
        }
        Button {
            text: "Calibrate RX"
            enabled: !backend.initializing && !backend.txBusy
            onClicked: backend.txController.calibrateGroup("rx")
        }
    }
    GridLayout {
        Layout.fillWidth: true
        columns: 2
        enabled: !backend.initializing && !backend.txController.state.exclusive
        readonly property var txState: backend.txController.state
        readonly property bool hasChirps: txState.beams.slice(0, txState.count).some(beam => beam.type === "lfm")
        id: replayControls

        Label { text: "Beams" }
        SpinBox {
            objectName: "radarBeamCount"
            from: 1
            to: backend.txController.state.beams.length
            value: backend.txController.state.count
            onValueModified: backend.txController.setSetting("count", value)
        }
        Label { text: "TX sample rate [MSa/s]" }
        ComboBox {
            objectName: "radarTxSampleRate"
            model: [80, 40, 20, 10, 5, 2.5]
            currentIndex: model.indexOf(backend.txSettings.fs_hz / 1000000)
            onActivated: backend.setTxSetting("fs_hz", model[currentIndex] * 1000000)
        }
        Label { text: "Chirp bandwidth [MHz]"; visible: replayControls.hasChirps }
        TX.IQTxNumber {
            objectName: "radarTxChirpBandwidth"
            visible: replayControls.hasChirps
            minimum: 0.001
            maximum: replayControls.txState.fs_hz / 1000000
            value: backend.txSettings.bandwidth_hz / 1000000
            onEdited: number => backend.setTxSetting("bandwidth_hz", number * 1000000)
            ToolTip.visible: hovered
            ToolTip.text: "Sweep bandwidth of the LFM chirps. Limited by the selected TX sample rate."
        }
        Label { text: qsTr("Replay buffer [samples at %1 MSa/s TX]").arg(replayControls.txState.fs_hz / 1000000) }
        ComboBox {
            objectName: "radarReplaySamples"
            model: replayControls.txState.sample_counts
            currentIndex: model.indexOf(replayControls.txState.samples)
            onActivated: backend.txController.setSetting("samples", model[currentIndex])
        }
        Label { text: "Chirps per replay (per LFM beam)"; visible: replayControls.hasChirps }
        ComboBox {
            objectName: "radarChirpsPerReplay"
            visible: replayControls.hasChirps
            model: replayControls.txState.chirp_counts
            currentIndex: model.indexOf(replayControls.txState.chirps_per_replay)
            onActivated: backend.txController.setSetting("chirps_per_replay", model[currentIndex])
        }
        Label {
            objectName: "radarRxChirpSpacing"
            Layout.columnSpan: 2
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            visible: replayControls.hasChirps
            readonly property real spacing: replayControls.txState.samples / replayControls.txState.chirps_per_replay
                * backend.rxSampleRateHz / replayControls.txState.fs_hz
            readonly property real chunks: Number((spacing / 256).toFixed(2))
            text: qsTr("Chirp spacing at %1 MSa/s RX: %2 samples (%3 %4)")
                .arg(backend.rxSampleRateHz / 1000000).arg(Number(spacing.toFixed(2)))
                .arg(chunks).arg(chunks === 1 ? qsTr("chunk") : qsTr("chunks"))
        }
    }
    CheckBox {
        text: "Extended power range"
        checked: backend.txController.state.unlocked
        onClicked: backend.txController.setSetting("unlocked", checked)
    }
    Label { text: "Beam 1 supplies the matched-filter reference."; Layout.fillWidth: true }
    CheckBox {
        objectName: "radarSlowScan"
        text: "Slow scan (beam 1)"
        checked: panel.scanState.scan_enabled
        onClicked: backend.txController.setScanEnabled(checked)
    }
    GridLayout {
        visible: panel.scanState.scan_enabled
        Layout.fillWidth: true
        columns: 3
        Label { text: "Angle" }
        Label { text: "Min (°)" }
        Label { text: "Max (°)" }
        Label { text: "Azimuth" }
        ScanBound { bound: 0 }
        ScanBound { bound: 1 }
        Label { text: "Elevation" }
        ScanBound { bound: 2 }
        ScanBound { bound: 3 }
        Label {
            visible: panel.scanState.scan_message.length > 0
            Layout.columnSpan: 3
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            text: panel.scanState.scan_message
        }
    }
    RadarBeamEditor {
        id: beamEditor
        controller: backend.txController
        Layout.fillWidth: true
    }
    Switch {
        text: "Beam-squint correction"
        checked: backend.txController.state.beams[beamEditor.beamIndex].squint
        onClicked: backend.txController.setBeam(beamEditor.beamIndex, "squint", checked)
    }
    GroupBox {
        title: "Transmit sensors (firmware IDs)"
        Layout.fillWidth: true
        enabled: !backend.initializing && !backend.txBusy
        ColumnLayout {
            anchors.fill: parent
            Repeater {
                model: backend.apertureGroups
                CheckBox {
                    required property var modelData
                    text: modelData.name + " · " + modelData.antennas + " antennas"
                    tristate: true
                    checkState: {
                        let selected = 0;
                        for (let b of modelData.boards)
                            for (let a = 0; a < 8; ++a)
                                if (backend.txSettings.tx_sensors.indexOf(b + "." + a) >= 0) ++selected;
                        return selected === 0 ? Qt.Unchecked : (selected === modelData.antennas ? Qt.Checked : Qt.PartiallyChecked);
                    }
                    nextCheckState: function() { return checkState === Qt.Checked ? Qt.Unchecked : Qt.Checked; }
                    onClicked: backend.setTxGroup(modelData.name, checkState === Qt.Checked)
                }
            }
            Repeater {
                model: backend.txBoardNames
                ColumnLayout {
                    id: boardRow
                    required property string modelData
                    Label { text: boardRow.modelData; Layout.preferredWidth: 100 }
                    CheckBox {
                        text: "All"
                        checked: {
                            for (let a = 0; a < 8; ++a)
                                if (backend.txSettings.tx_sensors.indexOf(boardRow.modelData + "." + a) < 0) return false;
                            return true;
                        }
                        onClicked: backend.setTxSensor(boardRow.modelData, -1, checked)
                    }
                    Flow {
                      Layout.fillWidth: true
                      Repeater {
                        model: 8
                        CheckBox {
                            required property int index
                            objectName: "txSensor_" + boardRow.modelData + "_" + index
                            text: index.toString()
                            checked: backend.txSettings.tx_sensors.indexOf(boardRow.modelData + "." + index) >= 0
                            onClicked: backend.setTxSensor(boardRow.modelData, index, checked)
                        }
                      }
                    }
                }
            }
        }
    }
    GridLayout {
        Layout.fillWidth: true
        Layout.alignment: Qt.AlignTop
        columns: 2
        enabled: !backend.initializing && !backend.txController.state.exclusive
        columnSpacing: 24
        Repeater {
            model: [
                {key: "frequency_mhz", label: "Center frequency [MHz]", min: 2310, max: 2640, scale: 1000, step: 1},
                {key: "tx_gain_a", label: "RF gain A", min: 0, max: 7},
                {key: "tx_gain_b", label: "RF gain B", min: 0, max: 7},
                {key: "tx_azimuth", label: "TX azimuth [degrees]", min: -90, max: 90, scale: 100},
                {key: "tx_elevation", label: "TX elevation [degrees]", min: -90, max: 90, scale: 100}
            ]
            RowLayout {
                id: numberRow
                required property var modelData
                Layout.columnSpan: 2
                Label { text: numberRow.modelData.label; Layout.preferredWidth: 270 }
                SpinBox {
                    enabled: !panel.scanState.scan_enabled || (numberRow.modelData.key !== "tx_azimuth" && numberRow.modelData.key !== "tx_elevation")
                    property real scale: numberRow.modelData.scale || 1
                    property real unit: numberRow.modelData.unit || 1
                    from: numberRow.modelData.min * scale
                    to: numberRow.modelData.max * scale
                    value: Math.round(backend.txSettings[numberRow.modelData.key] / unit * scale)
                    stepSize: numberRow.modelData.step || 1
                    editable: true
                    textFromValue: function(v, locale) { return Number(v / scale).toLocaleString(locale, "f", Math.round(Math.log10(scale))) }
                    valueFromText: function(t, locale) { return Math.round(Number.fromLocaleString(locale, t) * scale) }
                    onValueModified: backend.setTxSetting(numberRow.modelData.key, value / scale * unit)
                }
            }
        }
        Repeater {
            model: [
                {key: "tx_bandwidth", label: "TX analog filter [MHz]", values: backend.txRFBandwidths},
                {key: "tx_output", label: "TX output", values: ["antenna_r", "antenna_l", "reference", "isolated"]},
                {key: "tx_calibration", label: "TX calibration", values: ["reciprocity", "monitor"]},
                {key: "calibration_path", label: "Array calibration path", values: ["reference", "antenna_l", "antenna_r"]},
                {key: "timing_path", label: "Timing calibration path", values: ["reference", "antenna_r", "antenna_l"]}
            ]
            RowLayout {
                id: choiceRow
                required property var modelData
                Layout.columnSpan: 2
                Label { text: choiceRow.modelData.label; Layout.preferredWidth: 270 }
                ComboBox {
                    model: choiceRow.modelData.values
                    currentIndex: choiceRow.modelData.values.indexOf(backend.txSettings[choiceRow.modelData.key])
                    enabled: choiceRow.modelData.key !== "calibration_path" || backend.txSettings.tx_calibration !== "monitor"
                    onActivated: backend.setTxSetting(choiceRow.modelData.key, choiceRow.modelData.values[currentIndex])
                }
            }
        }
        Label {
            Layout.columnSpan: 2
            Layout.fillWidth: true
            text: "Reference timing uses the configured cable delays, with automatic gain recovery for weak splitter coupling. Antenna timing is optional and neglects direct-path travel time."
            wrapMode: Text.WordWrap
            font.pixelSize: 12
        }
    }
    Label {
        text: "Gain and beam edits keep calibration while the hardware epochs agree. Use Sync + Calibration to update any stale calibration and range zero."
        Layout.fillWidth: true
        wrapMode: Text.WordWrap
    }
    Item { Layout.preferredHeight: 40 }

}
