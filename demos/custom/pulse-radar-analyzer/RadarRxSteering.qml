import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ColumnLayout {
    id: root
    objectName: "radarRxSteering"
    Layout.fillWidth: true
    readonly property var beam: backend.dopplerRxBeam
    QtObject {
        id: steering
        property var state: ({count: 1, beams: [root.beam]})
        signal changed()
        onStateChanged: changed()
        function steer(index,u,v) { backend.steerRx(u,v) }
    }
    Label { text: "Doppler receive beam"; font.pixelSize: 18 }
    ComboBox {
        objectName: "rxBeamMode"
        Layout.fillWidth: true
        textRole: "text"; valueRole: "value"
        model: [{text:"Manual RX direction",value:"manual"},
                {text:"Parallel to TX beam 1",value:"tx_parallel"},
                {text:"Converge with TX beam 1",value:"tx_focus"}]
        currentIndex: ["manual","tx_parallel","tx_focus"].indexOf(root.beam.mode)
        onActivated: backend.setRxBeamSetting("rx_beam_mode",currentValue)
    }
    RadarBeamspace {
        objectPrefix: "rx"
        controller: steering
        beamIndex: 0
        Layout.fillWidth: true
        Layout.preferredHeight: 270
    }
    GridLayout {
        columns: 2
        Layout.fillWidth: true
        Label { text: "RX azimuth [°]" }
        TextField {
            objectName: "rxAzimuthField"
            Layout.fillWidth: true
            text: root.beam.azimuth.toFixed(2)
            selectByMouse: true
            validator: DoubleValidator { bottom: -90; top: 90; locale: "C" }
            onEditingFinished: if (acceptableInput) backend.setRxBeamAngles(Number(text),root.beam.elevation)
        }
        Label { text: "RX elevation [°]" }
        TextField {
            objectName: "rxElevationField"
            Layout.fillWidth: true
            text: root.beam.elevation.toFixed(2)
            selectByMouse: true
            validator: DoubleValidator { bottom: -90; top: 90; locale: "C" }
            onEditingFinished: if (acceptableInput) backend.setRxBeamAngles(root.beam.azimuth,Number(text))
        }
    }
    GridLayout {
        columns: 2
        Layout.fillWidth: true
        visible: root.beam.mode === "tx_focus"
        Repeater {
            model: [{label:"TX right of RX [m]",key:"tx_offset_right_m",field:"right"},
                    {label:"TX above RX [m]",key:"tx_offset_up_m",field:"up"},
                    {label:"TX ahead of RX [m]",key:"tx_offset_forward_m",field:"forward"},
                    {label:"Focus from TX [m]",key:"rx_focus_m",field:"focus"}]
            delegate: RowLayout {
                required property var modelData
                Layout.columnSpan: 2
                Layout.fillWidth: true
                Label { text: modelData.label; Layout.fillWidth: true }
                TextField {
                    Layout.preferredWidth: 95
                    text: Number(root.beam[modelData.field]).toString()
                    selectByMouse: true
                    validator: DoubleValidator { locale:"C"; notation:DoubleValidator.StandardNotation }
                    onEditingFinished: if (acceptableInput) backend.setRxBeamSetting(modelData.key,Number(text))
                }
            }
        }
    }
}
