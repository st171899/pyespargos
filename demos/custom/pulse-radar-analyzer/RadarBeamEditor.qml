import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
import QtQuick.Dialogs
import ESPARGOS.Tx 1.0
import "../common" as TX

// Local editor keeps the radar angle convention out of other demos.

GridLayout {
    id: root
    required property var controller
    property int beamIndex: 0
    property bool steeringFirst: false
    property bool sampleTiming: false
    readonly property var state: controller.state
    readonly property var beam: state.beams[beamIndex]
    onStateChanged: { if (beamIndex >= state.count) beamIndex = state.count-1 }
    columns: width < 720 ? 1 : 2
    columnSpacing: 24
    rowSpacing: 20
    Layout.minimumHeight: columns === 1 ? 900 : 560
    enabled: state.authorized && !state.exclusive && !state.closing
    TabBar {
        Layout.row: 0
        Layout.column: 0
        Layout.columnSpan: root.columns
        Layout.fillWidth: true
        currentIndex: root.beamIndex
        Repeater {
            model: root.state.count
            delegate: TabButton {
                required property int index
                text: "Beam " + (index+1)
                onClicked: root.beamIndex = index
            }
        }
    }
    ColumnLayout {
        Layout.row: root.columns === 1 && root.steeringFirst ? 2 : 1
        Layout.column: 0
        Layout.leftMargin: 15
        Layout.rightMargin: root.columns === 1 ? 15 : 0
        Layout.bottomMargin: 15
        Layout.preferredWidth: root.columns === 1 ? -1 : 320
        Layout.maximumWidth: root.columns === 1 ? Infinity : 340
        Layout.fillWidth: true
        Layout.fillHeight: true
        Label { text: "Waveform"; font.pixelSize: 18; Layout.bottomMargin: 10 }
        Rectangle {
            Layout.fillWidth: true
            Layout.bottomMargin: 12
            Layout.preferredHeight: 220
            Layout.minimumHeight: 220
            Layout.maximumHeight: 220
            color: "#11191e"
            border.color: "#405159"
            radius: 4
            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 10
                RowLayout {
                    Label { text: "Waveform preview"; Layout.fillWidth: true }
                    Label { text: "I"; color: "#60c7ef" }
                    Label { text: "Q"; color: "#ffa760" }
                }
                IQTxPlot {
                    objectName: "txWaveformPreview"
                    controller: root.controller
                    beamIndex: root.beamIndex
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    ToolTip.visible: previewHover.hovered
                    ToolTip.text: "Scroll to zoom at the pointer. Drag to pan. Shift + scroll zooms amplitude. Double-click to reset."
                    HoverHandler { id: previewHover }
                }
            }
        }
        GridLayout {
            Layout.fillWidth: true
            columns: 2
            columnSpacing: 16
            rowSpacing: 8
            Label { text: "Type" }
            ComboBox {
                Layout.fillWidth: true
                textRole: "label"
                valueRole: "value"
                model: [
                    {label: "Complex tone (CW)", value: "cw"},
                    {label: "Two tones", value: "two-tone"},
                    {label: "Linear chirp (LFM)", value: "lfm"},
                    {label: "Random noise", value: "noise"},
                    {label: "QPSK", value: "qpsk"},
                    {label: "I/Q file", value: "file"}
                ]
                currentIndex: ["cw","two-tone","lfm","noise","qpsk","file"].indexOf(root.beam.type)
                onActivated: root.controller.setBeam(root.beamIndex,"type",currentValue)
            }
            Label { text: root.sampleTiming ? "Amplitude / digital gain" : "Peak amplitude" }
            RowLayout {
                Layout.fillWidth: true
                visible: !root.sampleTiming
                Slider {
                    objectName: "txAmplitude"
                    Layout.fillWidth: true
                    from: 0
                    to: root.state.unlocked ? 1 : 0.4
                    stepSize: 0.001
                    value: root.beam.amplitude
                    onMoved: root.controller.setBeam(root.beamIndex,"amplitude",value)
                }
                Label { text: root.beam.amplitude.toFixed(3); Layout.preferredWidth: 48; horizontalAlignment: Text.AlignRight }
            }
            ColumnLayout {
                visible: root.sampleTiming
                Layout.fillWidth: true
                TX.IQTxNumber {
                    objectName: "radarSignalAmplitude"
                    Layout.fillWidth: true
                    value: root.beam.amplitude; minimum: 0; maximum: root.state.unlocked ? 1 : 0.4; decimals: 6
                    onEdited: number => root.controller.setBeam(root.beamIndex, "amplitude", number)
                }
                Label { text: root.beam.amplitude > 0 ? (20*Math.log10(root.beam.amplitude)).toFixed(2) + " dB" : "Muted (0 amplitude)" }
            }
            Label { text: "Offset (MHz)"; visible: root.beam.type === "cw" }
            TX.IQTxNumber { Layout.fillWidth: true; visible: root.beam.type === "cw"; value: root.beam.offset_mhz; minimum: -40; maximum: 40; onEdited: number => root.controller.setBeam(root.beamIndex,"offset_mhz",number) }
            Label { text: "First offset (MHz)"; visible: root.beam.type === "two-tone" }
            TX.IQTxNumber { Layout.fillWidth: true; visible: root.beam.type === "two-tone"; value: root.beam.first_mhz; minimum: -40; maximum: 40; onEdited: number => root.controller.setBeam(root.beamIndex,"first_mhz",number) }
            Label { text: "Second offset (MHz)"; visible: root.beam.type === "two-tone" }
            TX.IQTxNumber { Layout.fillWidth: true; visible: root.beam.type === "two-tone"; value: root.beam.second_mhz; minimum: -40; maximum: 40; onEdited: number => root.controller.setBeam(root.beamIndex,"second_mhz",number) }
            Label { text: "Sweep (MHz)"; visible: root.beam.type === "lfm" && !root.sampleTiming }
            RowLayout {
                visible: root.beam.type === "lfm" && !root.sampleTiming
                TX.IQTxNumber { Layout.preferredWidth: 80; value: root.beam.start_mhz; minimum: -40; maximum: 40; onEdited: number => root.controller.setBeam(root.beamIndex,"start_mhz",number) }
                Label { text: "to" }
                TX.IQTxNumber { Layout.preferredWidth: 80; value: root.beam.stop_mhz; minimum: -40; maximum: 40; onEdited: number => root.controller.setBeam(root.beamIndex,"stop_mhz",number) }
            }
            Label { text: "Duration (µs)"; visible: root.beam.type === "lfm" && !root.sampleTiming }
            TX.IQTxNumber { Layout.fillWidth: true; visible: root.beam.type === "lfm" && !root.sampleTiming; value: root.beam.duration_us; minimum: 0.0125; maximum: 102.4; decimals: 4; onEdited: number => root.controller.setBeam(root.beamIndex,"duration_us",number) }
            Label { text: "Delay (µs)"; visible: root.beam.type === "lfm" && !root.sampleTiming }
            TX.IQTxNumber { Layout.fillWidth: true; visible: root.beam.type === "lfm" && !root.sampleTiming; value: root.beam.delay_us; minimum: 0; maximum: 102.4; decimals: 4; onEdited: number => root.controller.setBeam(root.beamIndex,"delay_us",number) }
            Label { text: "Sweep (MHz)"; visible: root.sampleTiming && root.beam.type === "lfm" }
            Label { text: root.beam.start_mhz.toFixed(3) + " to " + root.beam.stop_mhz.toFixed(3); visible: root.sampleTiming && root.beam.type === "lfm" }
            Label { text: "Pulse length [samples]"; visible: root.sampleTiming && (!root.state.waveform_editor || root.beam.type === "lfm") }
            SpinBox {
                objectName: "radarSignalDuration"
                visible: root.sampleTiming && (!root.state.waveform_editor || root.beam.type === "lfm")
                from: 1; to: (root.state.pulse_period || 256) - (root.beam.delay_samples || 0)
                value: root.beam.duration_samples || 1; editable: true
                onValueModified: root.controller.setBeam(root.beamIndex, "duration_samples", value)
            }
            Label { text: "Delay (samples)"; visible: root.sampleTiming && (!root.state.waveform_editor || root.beam.type === "lfm") }
            SpinBox {
                objectName: "radarSignalDelay"
                visible: root.sampleTiming && (!root.state.waveform_editor || root.beam.type === "lfm")
                from: 0; to: (root.state.pulse_period || 256) - 1
                value: root.beam.delay_samples || 0; editable: true
                onValueModified: root.controller.setBeam(root.beamIndex, "delay_samples", value)
            }
            Button { text: "Upload I/Q file"; visible: root.beam.type === "file"; Layout.columnSpan: 2; onClicked: fileDialog.open() }
            Label { text: root.beam.file.split('/').pop() || "Choose a file"; visible: root.beam.type === "file"; Layout.columnSpan: 2; elide: Text.ElideMiddle; Layout.maximumWidth: 330 }
        }
        Item { Layout.fillHeight: true }
    }
    ColumnLayout {
        Layout.row: root.columns === 1 && !root.steeringFirst ? 2 : 1
        Layout.column: root.columns === 1 ? 0 : 1
        Layout.leftMargin: root.columns === 1 ? 15 : 0
        Layout.rightMargin: 15
        Layout.bottomMargin: 15
        Layout.fillWidth: true
        Layout.fillHeight: true
        Layout.minimumHeight: 360
        Label { text: "Steering"; font.pixelSize: 18; Layout.bottomMargin: 10; Layout.fillWidth: true; wrapMode: Text.Wrap }
        RadarBeamspace {
            controller: root.controller
            beamIndex: root.beamIndex
            onBeamSelected: index => root.beamIndex = index
            Layout.fillWidth: true
            Layout.fillHeight: true
        }
    }
    FileDialog { id: fileDialog; title: "Complex I/Q samples"; nameFilters: ["I/Q samples (*.npy *.csv *.txt)"]; onAccepted: root.controller.setBeam(root.beamIndex,"file",selectedFile.toString()) }
}
