import "../../common" as Common
import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

/**
 * Reusable IQ-sampling capture controls for demo app drawers.
 *
 * Provides the common ESPARGOS IQ interface: center frequency, sample rate
 * (ADC decimation), analog RX filter bandwidth, RF switch, gain and trigger
 * configuration (Interval / Accumulate / Signal / Radar, including holdoff), plus the time-sync
 * and phase-calibration actions. Mode handling is not exposed: the
 * application enters IQ mode at startup and restores WiFi/CSI mode on exit.
 *
 * The controller is the source of truth: values are loaded from it on
 * completion and every change is pushed immediately via set_iq_control.
 *
 * Usage inside a Common.AppDrawer (2-column GridLayout):
 *
 *     IQ.IQSettings {
 *         controller: iqcontrol        // IQController context property
 *         Layout.columnSpan: 2
 *         Layout.fillWidth: true
 *     }
 */
GridLayout {
	id: iqsettings
	enabled: controller && !controller.referenceBusy
	columns: 2
	columnSpacing: 16
	rowSpacing: 10

	// IQController backend (context property provided by the application)
	property var controller: null

	property bool _loading: true
	objectName: "iqCaptureSettings"

	// Named trigger fields, matching the controller HTTP API.
	property var triggerModes: [
		{ name: "Interval", mode: "interval", fields: [
			{k: "interval_chunks", l: "Interval chunks", v: "16384"},
			{k: "offset_chunks", l: "Offset chunks", v: "0"},
			{k: "burst_chunks", l: "Burst chunks", v: "4"}
		]},
		{ name: "Accumulate", mode: "accumulate", fields: [
			{k: "vector_chunks", l: "Vector chunks", v: "4"},
			{k: "interval_chunks", l: "Interval chunks", v: "32768"},
			{k: "offset_chunks", l: "Offset chunks", v: "0"}
		]},
		{ name: "Signal", mode: "signal", fields: [
			{k: "threshold", l: "Threshold", v: "64"},
			{k: "antennas", l: "Trigger antennas", v: "0,1,2,3,4,5,6,7"},
			{k: "holdoff_ms", l: "Holdoff ms", v: "1"},
			{k: "capture_chunks", l: "Capture chunks (56–112)", v: "56"},
			{k: "quiet_threshold", l: "Quiet threshold", v: "0"}
		]}
        ,{ name: "Radar", mode: "radar", fields: [
            {k: "vector_chunks", l: "Vector chunks", v: "1"},
            {k: "interval_chunks", l: "Pulse interval (chunks)", v: "24"},
            {k: "pulses", l: "Batch size (pulses)", v: "256"}
        ]}
	]
	property bool editableRadarVector: false
	property var triggerValues: triggerModes[0].fields.map(d => d.v)

	function triggerModeIndex(mode) {
		for (var i = 0; i < triggerModes.length; ++i) {
			if (triggerModes[i].mode === mode)
				return i
		}
		return 0
	}

	function setTriggerValue(index, value) {
		var values = triggerValues.slice()
		values[index] = value
		triggerValues = values
		pushConfig()
	}

	function collectConfig() {
		var selectedTrigger = triggerModes[triggerCombo.currentIndex]
		var trigger = {mode: selectedTrigger.mode}
		selectedTrigger.fields.forEach(function(field, index) {
			var value = String(triggerValues[index]).trim()
			trigger[field.k] = field.k === "antennas"
				? (value === "" ? [] : value.split(",").map(v => Number(v.trim())))
				: Number(value)
		})
		var config = {
			"rf_freq_hz": Math.round(freqField.value * 1e6),
			"adc_decimation": parseInt(decimationCombo.currentValue),
			"adc_source_sel": 15,
			"filter_bw_mhz": lpfSwitch.checked ? Math.round(lpfBwSlider.value) : 0,
			"gain_mode": agcSwitch.checked ? 0 : 1,
			"rx_gain": Math.round(rxGainSlider.value),
			"trigger": trigger
		}
		if (rfSwitchCombo.currentIndex >= 0)
			config.rf_switch = rfSwitchCombo.currentIndex
		return config
	}

	function pushConfig() {
		if (_loading || !controller)
			return
		controller.apply_config_json(JSON.stringify(collectConfig()))
	}

	function loadFromController() {
		if (!controller || controller.referenceBusy)
			return
		_loading = true
		try {
			var cfg = JSON.parse(controller.get_config_json())
			var rx = Array.isArray(cfg.receivers) && cfg.receivers.length > 0
				? cfg.receivers[0] : {}
			if (rx.rf_freq_hz && !freqField.editing)
				freqField.value = rx.rf_freq_hz / 1e6
			if (cfg.adc_decimation !== undefined) {
				var di = decimationCombo.indexOfValue(cfg.adc_decimation)
				if (di >= 0) decimationCombo.currentIndex = di
			}
			if (cfg.filter_bw_mhz !== undefined) {
				lpfSwitch.checked = cfg.filter_bw_mhz > 0
				if (cfg.filter_bw_mhz > 0)
					lpfBwSlider.value = Math.min(Math.max(cfg.filter_bw_mhz, lpfBwSlider.from), lpfBwSlider.to)
			}
			if (cfg.rf_switch !== undefined)
				rfSwitchCombo.currentIndex = typeof cfg.rf_switch === "number" ? cfg.rf_switch : -1
			if (rx.gain_mode !== undefined)
				agcSwitch.checked = rx.gain_mode === "auto"
			if (rx.rx_gain !== undefined)
				rxGainSlider.value = Math.min(Math.max(rx.rx_gain, rxGainSlider.from), rxGainSlider.to)
			if (cfg.trigger !== undefined) {
				triggerCombo.currentIndex = triggerModeIndex(cfg.trigger.mode)
				var defs = triggerModes[triggerCombo.currentIndex].fields
				var vals = []
				for (var i = 0; i < defs.length; ++i) {
					var w = cfg.trigger[defs[i].k]
					if (Array.isArray(w)) w = w.join(",")
					vals.push("" + (w !== undefined ? w : defs[i].v))
				}
				triggerValues = vals
			}
			gainPhaseSwitch.checked = controller.gain_phase_compensation
		} catch (e) {
			console.warn("IQSettings: could not load config: " + e)
		}
		_loading = false
	}

	Component.onCompleted: loadFromController()
	Connections {
		target: iqsettings.controller
		function onReferenceBusyChanged() {
			if (!iqsettings.controller.referenceBusy) iqsettings.loadFromController()
		}
	}

	Label { Layout.columnSpan: 2; text: "IQ Capture"; color: "#9fb3c8" }

	Button {
		objectName: "syncCalibrationButton"
		Layout.columnSpan: 2
		Layout.fillWidth: true
		text: "Sync + Calibration"
		enabled: controller && !controller.referenceBusy
		Material.background: !controller || controller.syncNeeded ? "#c53d3d" : "#227b3d"
		Material.foreground: "#ffffff"
		onClicked: if (controller) controller.sync_async()
		ToolTip.visible: hovered
		ToolTip.text: "Synchronize and calibrate the configured RX/TX sensors, verify the result, and restore capture settings. In the radar demo this applies the selected transmission setup, even with TX stopped."
	}

	Label { Layout.columnSpan: 2; text: "Corrections"; color: "#9fb3c8" }

	Label { text: "Gain phase"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	Switch {
		id: gainPhaseSwitch
		checked: true
		onToggled: if (controller) controller.set_gain_phase_compensation(checked)
		ToolTip.visible: hovered
		ToolTip.text: "Compensate deterministic phase jumps when automatic gain control crosses analog gain-element boundaries."
	}

	Label { text: "Center freq (MHz)"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	Common.NumberButton {
		id: freqField
		value: 2437
		title: "Center frequency"
		unit: "MHz"
		minimum: 2000
		maximum: 7000
		implicitWidth: 210
		onEdited: pushConfig()
	}

	Label { text: "Sample rate"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	ComboBox {
		id: decimationCombo
		implicitWidth: 210
		textRole: "text"
		valueRole: "value"
		currentIndex: 4
		model: [
			{ text: "80 MSa/s", value: 1 }, { text: "40 MSa/s", value: 2 },
			{ text: "20 MSa/s", value: 4 }, { text: "10 MSa/s", value: 6 },
			{ text: "8 MSa/s", value: 8 }, { text: "4 MSa/s", value: 10 }
		]
		onActivated: pushConfig()
	}

	// Analog RX (WifiRX0) low-pass filter: off = open (widest, ~54 MHz);
	// on = continuous cap-DAC tuning over the calibrated 13..54 MHz range
	// (firmware interpolates to the 6-bit DAC, ~0.5 MHz effective steps).
	// Only effective in the 20 MHz CBW path.
	Label { text: "Enable LPF"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	Switch {
		id: lpfSwitch
		checked: true
		onToggled: pushConfig()
		ToolTip.visible: hovered
		ToolTip.text: "Analog RX low-pass filter ahead of the ADC (anti-aliasing / adjacent-channel rejection). Off = open (widest, ~54 MHz)."
	}

	Label { text: "Bandwidth"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	Common.GainSlider {
		id: lpfBwSlider
		title: "Bandwidth"
		unit: "MHz"
		from: 13; to: 54; stepSize: 1; value: 40
		implicitWidth: 210
		enabled: lpfSwitch.checked
		onEdited: pushConfig()
	}

	Label { text: "RF switch"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	ComboBox {
		id: rfSwitchCombo
		displayText: currentIndex < 0 ? "Mixed" : currentText
		implicitWidth: 210
		model: ["Isolation", "Reference", "Antenna R", "Antenna L"]
		currentIndex: 2
		onActivated: pushConfig()
	}

	// Gain like the WiFi settings: AGC switch + manual RX gain slider (the
	// firmware's expert mode, gain_mode 2, is deliberately not exposed here;
	// a loaded expert config displays as manual).
	Label { text: "Automatic gain"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	Switch {
		id: agcSwitch
		checked: false
		onToggled: pushConfig()
		ToolTip.visible: hovered
		ToolTip.text: "Hardware AGC. Off: all sensors use the fixed manual RX gain below (comparable amplitudes across the array)."
	}

	Label { text: "RX Gain"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	Common.GainSlider {
		id: rxGainSlider
		title: "RX Gain"
		unit: "dB"
		from: 0; to: 76; stepSize: 1; value: 60
		implicitWidth: 210
		enabled: !agcSwitch.checked
		onEdited: pushConfig()
	}

	Label { text: "Trigger"; color: "#ffffff"; Layout.alignment: Qt.AlignRight; Layout.fillWidth: true }
	ComboBox {
		id: triggerCombo
        objectName: "iqTriggerSelector"
		implicitWidth: 210
		model: triggerModes.map(mode => mode.name)
		onActivated: {
			iqsettings.triggerValues = iqsettings.triggerModes[currentIndex].fields.map(d => d.v)
			pushConfig()
		}
		ToolTip.visible: hovered
		ToolTip.text: currentIndex === 2
			? "Array-wide wired-OR detection. Any enabled sensor may trigger; every sensor then streams the same capture. A 56-chunk capture contains the complete bank with the threshold crossing; larger values include more of the following bank. Enter the trigger antenna numbers as a comma-separated list."
			: ""
	}


	Flow {
		Layout.columnSpan: 2
		Layout.fillWidth: true
		spacing: 8
		Repeater {
			model: iqsettings.triggerModes[triggerCombo.currentIndex].fields
			ColumnLayout {
				required property int index
				required property var modelData
				spacing: 0
				Label { text: modelData.l; font.pixelSize: 10; color: "#9fb3c8" }
				TextField {
					visible: modelData.k === "antennas"
					text: iqsettings.triggerValues[index] ?? modelData.v
					implicitWidth: 125
					onEditingFinished: iqsettings.setTriggerValue(index, text)
				}
				Common.NumberButton {
					visible: modelData.k !== "antennas"
					enabled: iqsettings.editableRadarVector || triggerCombo.currentText !== "Radar" || modelData.k !== "vector_chunks"
					title: modelData.l
					value: visible ? Number(iqsettings.triggerValues[index] ?? modelData.v) : 0
					minimum: 0
					decimals: modelData.k === "holdoff_ms" ? 2 : 0
					implicitWidth: 92
					assignOnEdit: false
					onEdited: number => iqsettings.setTriggerValue(index, number)
				}
			}
		}
	}
}
