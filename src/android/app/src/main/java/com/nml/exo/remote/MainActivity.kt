package com.nml.exo.remote

import android.Manifest
import android.bluetooth.BluetoothAdapter
import android.content.Intent
import android.content.res.ColorStateList
import android.content.pm.PackageManager
import android.graphics.Color
import android.graphics.drawable.ColorDrawable
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.os.VibrationEffect
import android.os.VibratorManager
import android.provider.Settings
import android.view.HapticFeedbackConstants
import android.view.View
import android.widget.LinearLayout
import android.widget.SeekBar
import android.widget.TextView
import android.widget.Toast
import androidx.activity.OnBackPressedCallback
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.LinearSnapHelper
import androidx.recyclerview.widget.RecyclerView
import com.google.android.material.button.MaterialButton
import com.nml.exo.remote.databinding.ActivityMainBinding
import kotlin.math.abs
import java.util.Locale

class MainActivity : AppCompatActivity() {
    private lateinit var binding: ActivityMainBinding
    private lateinit var bluetooth: BluetoothSerialManager
    private var connected = false
    private var heartbeatAlive = false
    private var remoteInterfaceOpen = false
    /** Aggregate torque state: true means all reported motors are enabled. */
    private var motorEnabled: Boolean? = null
    /** Explicit firmware-reported motor fault; null is represented as non-fault. */
    private var motorError = false
    private var firmwareInfo: String? = null
    private var currentScreen = Screen.HOME
    private val jointPoseHandler = Handler(Looper.getMainLooper())
    private var pendingJointPoseCommand: String? = null
    private var lastJointPoseSentAt = 0L
    private val jointPoseSendRunnable = object : Runnable {
        override fun run() {
            val command = pendingJointPoseCommand ?: return
            val now = SystemClock.elapsedRealtime()
            val wait = (100L - (now - lastJointPoseSentAt)).coerceAtLeast(0L)
            if (wait > 0L) {
                jointPoseHandler.postDelayed(this, wait)
                return
            }
            pendingJointPoseCommand = null
            lastJointPoseSentAt = now
            if (connected && currentScreen == Screen.JOINTS) sendCommand(command)
        }
    }

    private enum class RemoteOledPhase { HIDDEN, NAVIGATE, FOCUS, CONFIRM, FEEDBACK }

    private var remoteOledPhase = RemoteOledPhase.HIDDEN
    private var remoteSelected = 0
    private var remoteFocusSelected = 0
    private var remoteFocusedJoint: String? = null
    private var remoteFeedback = "Waiting..."
    private val remoteMenuLabels = listOf(
        "ASSIST", "FOCUS", "MOTORS ON", "MOTORS OFF", "RESET MOTORS", "CLOSE"
    )
    private val remoteFocusLabels = listOf(
        "CLEAR", "WRIST", "THUMBADD", "INDEX", "MIDDLE", "RING", "PINKY"
    )

    private enum class Screen(val title: String) {
        HOME("Exo Remote"),
        REMOTE("Remote"),
        TERMINAL("Serial terminal"),
        JOINTS("Joint pose"),
        POSES("Gesture poses")
    }

    private val permissionsLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) { permissions ->
        if (permissions.values.all { it }) showDevicePicker()
        else toast("Bluetooth permission is required to connect to the exo")
    }

    private val enableBluetoothLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode == RESULT_OK) showDevicePicker()
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)
        bluetooth = BluetoothSerialManager(this)
        configureSystemBars()

        binding.deviceIndicatorButton.setOnClickListener { openDeviceControls() }
        binding.homeButton.setOnClickListener {
            performTapHaptic(binding.homeButton)
            if (sendCommand("home:all")) {
                toast("Home command sent")
            } else {
                toast("Connect to the exo before homing")
            }
        }
        binding.motorToggleButton.setOnClickListener {
            performTapHaptic(binding.motorToggleButton)
            val enable = motorEnabled != true
            if (sendCommand(if (enable) "enable:all" else "disable:all")) {
                motorEnabled = enable
                renderMotorToggle()
                toast(if (enable) "Motors enabled" else "Motors disabled")
            } else {
                toast("Connect to the exo before changing motor power")
            }
        }
        binding.headerHelp.setOnClickListener { showHelp() }
        binding.screenBack.setOnClickListener { showHome() }
        bluetooth.state.observe(this) { renderConnection(it) }
        bluetooth.heartbeatAlive.observe(this) {
            heartbeatAlive = it
            if (currentScreen == Screen.REMOTE) renderRemoteOled(binding.screenContainer)
        }
        bluetooth.deviceInfo.observe(this) {
            firmwareInfo = it
            parseMotorError(it)?.let { hasError ->
                motorError = hasError
                renderMotorToggle()
            }
            parseMotorState(it)?.let { enabled ->
                motorEnabled = enabled
                renderMotorToggle()
            }
            it?.let { report -> appendTerminalLine("INFO\n$report") }
        }
        bluetooth.received.observe(this) { appendReceived(it) }

        onBackPressedDispatcher.addCallback(this, object : OnBackPressedCallback(true) {
            override fun handleOnBackPressed() {
                if (currentScreen == Screen.HOME) finish() else showHome()
            }
        })

        showHome()
    }

    private fun configureSystemBars() {
        WindowCompat.setDecorFitsSystemWindows(window, false)
        WindowInsetsControllerCompat(window, window.decorView).apply {
            isAppearanceLightStatusBars = false
            isAppearanceLightNavigationBars = false
        }

        val left = binding.root.paddingLeft
        val top = binding.root.paddingTop
        val right = binding.root.paddingRight
        val bottom = binding.root.paddingBottom
        ViewCompat.setOnApplyWindowInsetsListener(binding.root) { view, insets ->
            val bars = insets.getInsets(WindowInsetsCompat.Type.systemBars())
            view.setPadding(left + bars.left, top + bars.top, right + bars.right, bottom + bars.bottom)
            insets
        }
        ViewCompat.requestApplyInsets(binding.root)
    }

    private fun showHome() {
        cancelPendingJointPoseSend()
        currentScreen = Screen.HOME
        binding.screenBack.visibility = View.GONE
        binding.screenTitle.text = Screen.HOME.title
        binding.screenContainer.removeAllViews()
        val view = layoutInflater.inflate(R.layout.screen_home, binding.screenContainer, false)
        binding.screenContainer.addView(view)

        val cards = listOf(
            HomeCarouselCard("REMOTE", R.drawable.icon_remote, "Open remote controls"),
            HomeCarouselCard("TERMINAL", R.drawable.icon_terminal, "Open serial terminal"),
            HomeCarouselCard("JOINTS", R.drawable.icon_joints, "Open joint pose controls"),
            HomeCarouselCard("POSES", R.drawable.pose_hand_open, "Open gesture pose controls")
        )
        val carousel = view.findViewById<RecyclerView>(R.id.home_carousel)
        val hint = view.findViewById<TextView>(R.id.home_carousel_hint)
        val layoutManager = LinearLayoutManager(this, LinearLayoutManager.HORIZONTAL, false)
        val adapter = HomeCarouselAdapter(cards) { index ->
            when (index) {
                0 -> showRemote()
                1 -> showTerminal()
                2 -> showJoints()
                else -> showPoses()
            }
        }
        carousel.layoutManager = layoutManager
        carousel.adapter = adapter
        StartAlignedSnapHelper().attachToRecyclerView(carousel)

        fun updateCarouselVisuals() {
            applyHomeCarouselTransforms(carousel)
            val first = layoutManager.findFirstVisibleItemPosition()
            if (first != RecyclerView.NO_POSITION) {
                val index = Math.floorMod(first, cards.size)
                val direction = if (index == cards.lastIndex) "← / →" else "Swipe →"
                hint.text = "${cards[index].label}  ·  $direction  ·  ${index + 1} / ${cards.size}"
            }
        }

        carousel.addOnScrollListener(object : RecyclerView.OnScrollListener() {
            override fun onScrolled(recyclerView: RecyclerView, dx: Int, dy: Int) {
                updateCarouselVisuals()
            }

            override fun onScrollStateChanged(recyclerView: RecyclerView, newState: Int) {
                if (newState == RecyclerView.SCROLL_STATE_IDLE) updateCarouselVisuals()
            }
        })
        carousel.post {
            layoutManager.scrollToPositionWithOffset(adapter.initialPosition, 0)
            updateCarouselVisuals()
        }
    }

    private fun applyHomeCarouselTransforms(carousel: RecyclerView) {
        if (carousel.width == 0) return
        val center = carousel.paddingLeft +
            (carousel.width - carousel.paddingLeft - carousel.paddingRight) / 2f
        val maxDistance = carousel.width * 0.72f
        val density = resources.displayMetrics.density
        for (index in 0 until carousel.childCount) {
            val child = carousel.getChildAt(index)
            val childCenter = child.left + child.width / 2f
            val distance = abs(childCenter - center)
            val normalized = (distance / maxDistance).coerceIn(0f, 1f)
            val emphasis = 1f - normalized
            child.scaleX = 0.90f + emphasis * 0.10f
            child.scaleY = 0.90f + emphasis * 0.10f
            child.rotationY = ((center - childCenter) / carousel.width) * 9f
            child.translationZ = emphasis * 12f * density
            child.alpha = 0.86f + emphasis * 0.14f
            child.cameraDistance = 9000f * density
        }
    }

    private fun showHelp() {
        AlertDialog.Builder(this)
            .setTitle("Exo Remote")
            .setMessage("Remote uses newline-framed ASCII commands over the HC-05. The USB protobuf-v2 build does not change the Bluetooth command path.")
            .setPositiveButton("Close", null)
            .show()
    }

    private fun showRemote() {
        cancelPendingJointPoseSend()
        currentScreen = Screen.REMOTE
        binding.screenBack.visibility = View.VISIBLE
        binding.screenTitle.text = Screen.REMOTE.title
        binding.screenContainer.removeAllViews()
        val view = layoutInflater.inflate(R.layout.screen_remote, binding.screenContainer, false)
        binding.screenContainer.addView(view)

        bindRemoteButton(view, R.id.remote_up) { sendRemoteAction("up") }
        bindRemoteButton(view, R.id.remote_down) { sendRemoteAction("down") }
        bindRemoteButton(view, R.id.remote_left) { sendRemoteAction("left") }
        bindRemoteButton(view, R.id.remote_right) { sendRemoteAction("right") }
        bindRemoteButton(view, R.id.remote_primary) { sendRemoteAction("primary") }
        bindRemoteButton(view, R.id.remote_secondary) { sendRemoteAction("secondary") }
        bindRemoteAlias(view, R.id.remote_primary_label, R.id.remote_primary)
        bindRemoteAlias(view, R.id.remote_secondary_label, R.id.remote_secondary)
        bindRemoteAlias(view, R.id.remote_start_label, R.id.remote_start)
        view.findViewById<MaterialButton>(R.id.remote_sync).setOnClickListener { button ->
            performTapHaptic(button)
            resynchronizeRemoteMenu(view)
        }
        // The inset mirrors the physical OLED, but its current row is also a
        // useful confirmation affordance: tapping YES/Continue invokes the
        // same primary action as the A button.
        view.findViewById<TextView>(R.id.remote_oled_current).setOnClickListener {
            view.findViewById<MaterialButton>(R.id.remote_primary).performClick()
        }
        bindRemoteButton(view, R.id.remote_start) {
            val opening = !remoteInterfaceOpen
            val transmitted = sendCommand(if (opening) "remote:open" else "remote:close")
            if (transmitted) {
                remoteInterfaceOpen = opening
                remoteOledPhase = if (opening) RemoteOledPhase.NAVIGATE else RemoteOledPhase.HIDDEN
                remoteSelected = 0
                remoteFocusSelected = 0
                requestRemoteState()
            }
            updateRemoteStatus(view)
            null
        }
        bindRemoteButton(view, R.id.remote_select, "select")
        updateRemoteStatus(view)
        if (connected) resynchronizeRemoteMenu(view)
    }

    private fun resynchronizeRemoteMenu(root: View? = null) {
        if (!connected) {
            toast("Connect to the exo before synchronizing the OLED")
            root?.let { updateRemoteStatus(it) }
            return
        }

        // Match the firmware's idempotent sync boundary locally immediately;
        // the acknowledgement below confirms that the command reached the
        // OLED-side state machine.
        remoteInterfaceOpen = true
        remoteOledPhase = RemoteOledPhase.NAVIGATE
        remoteSelected = 0
        remoteFocusSelected = remoteFocusedJoint?.let { remoteFocusLabels.indexOf(it) }
            ?.takeIf { it >= 0 } ?: 0
        sendCommand("remote:sync")
        root?.let { updateRemoteStatus(it) }
    }

    private fun sendRemoteAction(action: String): String? {
        val transmitted = sendCommand("remote:$action")
        if (transmitted) {
            applyRemoteAction(action)
            requestRemoteState()
        }
        return null
    }

    private fun requestRemoteState() {
        if (connected) sendCommand("remote:state")
    }

    private fun bindRemoteButton(root: View, id: Int, action: String) {
        bindRemoteButton(root, id) { "remote:$action" }
    }

    private fun bindRemoteButton(root: View, id: Int, command: () -> String?) {
        val button = root.findViewById<MaterialButton>(id)
        button.setOnClickListener {
            performTapHaptic(button)
            button.isPressed = true
            button.postDelayed({ button.isPressed = false }, 150L)
            command()?.let { sendCommand(it) }
        }
    }

    private fun bindRemoteAlias(root: View, aliasId: Int, targetId: Int) {
        root.findViewById<View>(aliasId).setOnClickListener {
            root.findViewById<MaterialButton>(targetId).performClick()
        }
    }

    private fun performTapHaptic(view: View) {
        if (view.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY)) return

        // Some phones report virtual-key haptics as unavailable even when the
        // user has enabled touch feedback. Use a short, low-amplitude fallback
        // without creating a runtime permission prompt.
        val hapticsEnabled = android.provider.Settings.System.getInt(
            contentResolver,
            "haptic_feedback_enabled",
            1
        ) != 0
        if (!hapticsEnabled) return

        getSystemService(VibratorManager::class.java)
            ?.defaultVibrator
            ?.takeIf { it.hasVibrator() }
            ?.vibrate(VibrationEffect.createOneShot(20L, 60))
    }

    private fun updateRemoteStatus(root: View) {
        root.findViewById<TextView>(R.id.remote_input_status).text =
            if (connected) "Connected · commands transmit" else "Preview only · nothing transmits"
        if (connected && remoteInterfaceOpen) {
            root.findViewById<TextView>(R.id.remote_input_status).text = "Connected - OLED menu open"
        }
        renderRemoteOled(root)
    }

    private fun applyRemoteAction(action: String) {
        if (!remoteInterfaceOpen) return
        when (action) {
            "up", "left" -> when (remoteOledPhase) {
                RemoteOledPhase.NAVIGATE ->
                    remoteSelected = (remoteSelected + remoteMenuLabels.size - 1) % remoteMenuLabels.size
                RemoteOledPhase.FOCUS ->
                    remoteFocusSelected = (remoteFocusSelected + remoteFocusLabels.size - 1) % remoteFocusLabels.size
                else -> Unit
            }
            "down", "right" -> when (remoteOledPhase) {
                RemoteOledPhase.NAVIGATE ->
                    remoteSelected = (remoteSelected + 1) % remoteMenuLabels.size
                RemoteOledPhase.FOCUS ->
                    remoteFocusSelected = (remoteFocusSelected + 1) % remoteFocusLabels.size
                else -> Unit
            }
            "primary" -> when (remoteOledPhase) {
                RemoteOledPhase.NAVIGATE -> remoteOledPhase =
                    if (remoteSelected == 1) RemoteOledPhase.FOCUS else RemoteOledPhase.CONFIRM
                RemoteOledPhase.FOCUS -> {
                    remoteFocusedJoint = remoteFocusLabels[remoteFocusSelected]
                        .takeUnless { it == "CLEAR" }
                    remoteOledPhase = RemoteOledPhase.NAVIGATE
                }
                RemoteOledPhase.CONFIRM -> {
                    remoteOledPhase = RemoteOledPhase.FEEDBACK
                    remoteFeedback = "Waiting..."
                }
                RemoteOledPhase.FEEDBACK -> remoteOledPhase = RemoteOledPhase.NAVIGATE
                RemoteOledPhase.HIDDEN -> Unit
            }
            "secondary" -> when (remoteOledPhase) {
                RemoteOledPhase.NAVIGATE -> {
                    remoteInterfaceOpen = false
                    remoteOledPhase = RemoteOledPhase.HIDDEN
                }
                RemoteOledPhase.FOCUS -> remoteOledPhase = RemoteOledPhase.NAVIGATE
                RemoteOledPhase.CONFIRM, RemoteOledPhase.FEEDBACK ->
                    remoteOledPhase = RemoteOledPhase.NAVIGATE
                RemoteOledPhase.HIDDEN -> Unit
            }
        }
        if (currentScreen == Screen.REMOTE) updateRemoteStatus(binding.screenContainer)
    }

    private fun remoteMenuLabel(index: Int): String =
        if (index == 1 && remoteFocusedJoint != null) {
            "FOCUS ${remoteFocusedJoint}"
        } else {
            remoteMenuLabels[index]
        }

    private fun renderRemoteOled(root: View) {
        val title = root.findViewById<TextView>(R.id.remote_oled_title) ?: return
        val connection = root.findViewById<TextView>(R.id.remote_oled_connection)
        val previous = root.findViewById<TextView>(R.id.remote_oled_previous)
        val current = root.findViewById<TextView>(R.id.remote_oled_current)
        val next = root.findViewById<TextView>(R.id.remote_oled_next)
        val primaryLabel = root.findViewById<TextView>(R.id.remote_primary_label)
        val secondaryLabel = root.findViewById<TextView>(R.id.remote_secondary_label)
        val startLabel = root.findViewById<TextView>(R.id.remote_start_label)

        startLabel.text = if (remoteInterfaceOpen) "Close Menu" else "Open Menu"
        startLabel.visibility = View.VISIBLE
        val actionLabelsVisible = remoteInterfaceOpen && remoteOledPhase != RemoteOledPhase.HIDDEN
        primaryLabel.visibility = if (actionLabelsVisible) View.VISIBLE else View.GONE
        secondaryLabel.visibility = if (actionLabelsVisible) View.VISIBLE else View.GONE
        primaryLabel.text = if (remoteOledPhase == RemoteOledPhase.FEEDBACK) "Continue" else "Confirm"
        secondaryLabel.text = if (remoteOledPhase == RemoteOledPhase.FEEDBACK) "Back" else "Cancel"

        connection.text = if (heartbeatAlive) "BT LIVE" else if (connected) "BT WAIT" else "BT OFF"
        connection.setTextColor(ContextCompat.getColor(this, if (heartbeatAlive) {
            R.color.status_connected
        } else {
            R.color.status_disconnected
        }))

        when (remoteOledPhase) {
            RemoteOledPhase.HIDDEN -> {
                title.text = "REMOTE"
                previous.text = ""
                current.text = "Menu closed"
                next.text = "Start = open"
            }
            RemoteOledPhase.NAVIGATE -> {
                title.text = "OLED MENU"
                previous.text = "^ ${remoteMenuLabel((remoteSelected + remoteMenuLabels.size - 1) % remoteMenuLabels.size)}"
                current.text = "> ${remoteMenuLabel(remoteSelected)}"
                next.text = "v ${remoteMenuLabel((remoteSelected + 1) % remoteMenuLabels.size)}"
            }
            RemoteOledPhase.FOCUS -> {
                title.text = "FOCUS"
                previous.text = "^ ${remoteFocusLabels[(remoteFocusSelected + remoteFocusLabels.size - 1) % remoteFocusLabels.size]}"
                current.text = "> ${remoteFocusLabels[remoteFocusSelected % remoteFocusLabels.size]}"
                next.text = "v ${remoteFocusLabels[(remoteFocusSelected + 1) % remoteFocusLabels.size]}"
            }
            RemoteOledPhase.CONFIRM -> {
                title.text = "CONFIRM"
                previous.text = "Run ${remoteMenuLabel(remoteSelected)}?"
                current.text = "YES"
                next.text = "NO"
            }
            RemoteOledPhase.FEEDBACK -> {
                title.text = "REMOTE"
                previous.text = remoteFeedback
                current.text = "Continue"
                next.text = "Back"
            }
        }
    }

    private fun showTerminal() {
        cancelPendingJointPoseSend()
        currentScreen = Screen.TERMINAL
        binding.screenBack.visibility = View.VISIBLE
        binding.screenTitle.text = Screen.TERMINAL.title
        binding.screenContainer.removeAllViews()
        val view = layoutInflater.inflate(R.layout.screen_terminal, binding.screenContainer, false)
        binding.screenContainer.addView(view)

        val input = view.findViewById<TextView>(R.id.terminal_input)
        view.findViewById<View>(R.id.terminal_send).setOnClickListener { sendTerminalInput(input) }
        view.findViewById<View>(R.id.terminal_help).setOnClickListener {
            input.text = android.text.SpannableString("help")
            sendTerminalInput(input)
        }
        view.findViewById<View>(R.id.terminal_info).setOnClickListener {
            input.text = android.text.SpannableString("info")
            sendTerminalInput(input)
        }
        view.findViewById<View>(R.id.terminal_stop).setOnClickListener {
            input.text = android.text.SpannableString("stop:all")
            sendTerminalInput(input)
        }
    }

    private fun sendTerminalInput(input: TextView) {
        val command = input.text.toString().trim()
        if (command.isNotEmpty()) sendCommand(command)
    }

    private fun showJoints() {
        cancelPendingJointPoseSend()
        currentScreen = Screen.JOINTS
        binding.screenBack.visibility = View.VISIBLE
        binding.screenTitle.text = Screen.JOINTS.title
        binding.screenContainer.removeAllViews()
        val view = layoutInflater.inflate(R.layout.screen_joints, binding.screenContainer, false)
        binding.screenContainer.addView(view)
        prepareDirectPoseView()

        val sliderIds = intArrayOf(
            R.id.joint_wrist, R.id.joint_thumb, R.id.joint_index,
            R.id.joint_middle, R.id.joint_ring, R.id.joint_pinky
        )
        val valueIds = intArrayOf(
            R.id.joint_wrist_value, R.id.joint_thumb_value, R.id.joint_index_value,
            R.id.joint_middle_value, R.id.joint_ring_value, R.id.joint_pinky_value
        )
        val sliders = sliderIds.map { view.findViewById<SeekBar>(it) }
        sliders.forEachIndexed { index, slider ->
            slider.setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(seekBar: SeekBar?, progress: Int, fromUser: Boolean) {
                    view.findViewById<TextView>(valueIds[index]).text = signedJointValue(progress).toString()
                    updateJointPreview(view, sliders)
                    if (fromUser && connected) scheduleJointPoseSend(buildJointCommand(sliders))
                }
                override fun onStartTrackingTouch(seekBar: SeekBar?) = Unit
                override fun onStopTrackingTouch(seekBar: SeekBar?) = Unit
            })
        }
        view.findViewById<View>(R.id.joint_reset).setOnClickListener {
            sliders.forEach { it.progress = 100 }
        }
        view.findViewById<View>(R.id.joint_send).setOnClickListener {
            pendingJointPoseCommand = null
            jointPoseHandler.removeCallbacks(jointPoseSendRunnable)
            sendCommand(buildJointCommand(sliders))
        }
        updateJointPreview(view, sliders)
    }

    private fun showPoses() {
        cancelPendingJointPoseSend()
        currentScreen = Screen.POSES
        binding.screenBack.visibility = View.VISIBLE
        binding.screenTitle.text = Screen.POSES.title
        binding.screenContainer.removeAllViews()
        val view = layoutInflater.inflate(R.layout.screen_poses, binding.screenContainer, false)
        binding.screenContainer.addView(view)
        prepareDirectPoseView()

        bindPoseCard(view, R.id.pose_hand_open, "set_gesture:grasp:open")
        bindPoseCard(view, R.id.pose_hand_closed, "set_gesture:grasp:close")
        bindPoseCard(view, R.id.pose_index_pinch, "set_gesture:pinch_index:close")
        bindPoseCard(view, R.id.pose_middle_pinch, "set_gesture:pinch_middle:close")
    }

    private fun bindPoseCard(root: View, id: Int, command: String) {
        val card = root.findViewById<View>(id)
        card.setOnClickListener {
            performTapHaptic(card)
            card.isPressed = true
            card.postDelayed({ card.isPressed = false }, 150L)
            sendCommand(command)
        }
    }

    private fun updateJointPreview(root: View, sliders: List<SeekBar>) {
        root.findViewById<TextView>(R.id.joint_command_preview).text = buildJointCommand(sliders)
    }

    private fun signedJointValue(progress: Int): Int = progress - 100

    private fun buildJointCommand(sliders: List<SeekBar>): String {
        val values = sliders.map { signedJointValue(it.progress) }
        // Firmware order is thumb:index:middle:ring:pinky[:wrist].
        return "set_finger_angles:${values[1]}:${values[2]}:${values[3]}:${values[4]}:${values[5]}:${values[0]}"
    }

    private fun sendCommand(command: String): Boolean {
        val clean = command.trim()
        if (clean.isEmpty()) return false
        val transmitted = connected && bluetooth.send(clean)
        val display = if (transmitted) "TX  $clean" else "WOULD SEND  $clean"
        (findVisibleTextView(R.id.remote_last_message)
            ?: findVisibleTextView(R.id.pose_last_message)
            ?: findVisibleTextView(R.id.joint_last_message))?.text = display
        appendTerminalLine(display)
        return transmitted
    }

    private fun appendReceived(message: String) {
        when {
            message.startsWith("OK: Assist calibration started", ignoreCase = true) ||
                message.startsWith("OK: Assist already ready", ignoreCase = true) ||
                message.startsWith("OK: Assist already active", ignoreCase = true) ||
                message.equals("OK: Assist started", ignoreCase = true) ->
                bluetooth.setAssistLeaseActive(true)
            message.equals("OK: Assist stopped", ignoreCase = true) ||
                message.equals("OK: Motors reset", ignoreCase = true) ->
                bluetooth.setAssistLeaseActive(false)
        }
        parseMotorError(message)?.let { hasError ->
            motorError = hasError
            renderMotorToggle()
        }
        if (message.startsWith("ERROR: remote ready_curpos", ignoreCase = true)) {
            // The direct-pose preparation macro did not certify the fleet.
            // Do not leave the optimistic enabled state displayed.
            motorEnabled = null
            renderMotorToggle()
        }
        parseMotorState(message)?.let { enabled ->
            motorEnabled = enabled
            renderMotorToggle()
        }
        val authoritativeState = applyAuthoritativeRemoteState(message)
        when {
            authoritativeState -> Unit
            message.equals("OK: remote menu opened", ignoreCase = true) -> {
                remoteInterfaceOpen = true
                remoteOledPhase = RemoteOledPhase.NAVIGATE
                remoteSelected = 0
            }
            message.equals("OK: remote menu closed", ignoreCase = true) -> {
                remoteInterfaceOpen = false
                remoteOledPhase = RemoteOledPhase.HIDDEN
            }
            message.startsWith("OK: confirm ", ignoreCase = true) ->
                remoteOledPhase = RemoteOledPhase.CONFIRM
            message.equals("OK: assist focus menu", ignoreCase = true) ||
                message.equals("OK: assist focus navigation", ignoreCase = true) ->
                remoteOledPhase = RemoteOledPhase.FOCUS
            message.equals("OK: assist focus cleared", ignoreCase = true) -> {
                remoteFocusedJoint = null
                remoteOledPhase = RemoteOledPhase.NAVIGATE
            }
            message.startsWith("OK: assist focus ", ignoreCase = true) ->
                {
                    remoteFocusedJoint = message.substringAfter("OK: assist focus ")
                        .trim()
                        .uppercase(Locale.US)
                        .ifBlank { null }
                    remoteOledPhase = RemoteOledPhase.NAVIGATE
                }
            message.equals("OK: remote cancelled", ignoreCase = true) ||
                message.equals("OK: remote navigation", ignoreCase = true) ||
                message.equals("OK: remote feedback", ignoreCase = true) ->
                remoteOledPhase = RemoteOledPhase.NAVIGATE
            message.startsWith("OK: ", ignoreCase = true) && remoteInterfaceOpen -> {
                remoteFeedback = message.substringAfter(": ").trim()
                remoteOledPhase = RemoteOledPhase.FEEDBACK
            }
        }
        if (currentScreen == Screen.REMOTE) updateRemoteStatus(binding.screenContainer)
        val display = "RX  $message"
        (findVisibleTextView(R.id.remote_last_message)
            ?: findVisibleTextView(R.id.pose_last_message)
            ?: findVisibleTextView(R.id.joint_last_message))?.text = display
        appendTerminalLine(display)
    }

    /**
     * Applies the firmware's authoritative remote phase/selection snapshot.
     * This is intentionally parsed independently from action acknowledgements:
     * an acknowledgement can be delayed or lost while the read-only state
     * query still tells the app which OLED page is actually active.
     */
    private fun applyAuthoritativeRemoteState(message: String): Boolean {
        val isState = message.startsWith("OK: remote state", ignoreCase = true) ||
            message.startsWith("OK: remote menu synchronized", ignoreCase = true)
        if (!isState) return false

        fun field(name: String): String? =
            Regex("(?:^| )$name=([^ ]+)", RegexOption.IGNORE_CASE)
                .find(message)?.groupValues?.getOrNull(1)

        val phase = field("phase")?.lowercase(Locale.US) ?: return false
        val selected = field("selected")?.toIntOrNull() ?: 0
        val focusSelected = field("focus_selected")?.toIntOrNull() ?: selected
        val focus = field("focus")?.uppercase(Locale.US)
        remoteFocusedJoint = focus?.takeUnless { it == "CLEAR" || it == "UNKNOWN" }
        remoteSelected = selected.coerceIn(0, remoteMenuLabels.lastIndex)
        remoteFocusSelected = focusSelected.coerceIn(0, remoteFocusLabels.lastIndex)
        remoteOledPhase = when (phase) {
            "navigate" -> RemoteOledPhase.NAVIGATE
            "focus" -> RemoteOledPhase.FOCUS
            "confirm" -> RemoteOledPhase.CONFIRM
            "feedback" -> RemoteOledPhase.FEEDBACK
            else -> RemoteOledPhase.HIDDEN
        }
        remoteInterfaceOpen = remoteOledPhase != RemoteOledPhase.HIDDEN

        Regex("(?:^| )message=(.*)$", RegexOption.IGNORE_CASE)
            .find(message)?.groupValues?.getOrNull(1)
            ?.takeIf { it.isNotBlank() }
            ?.let { remoteFeedback = it }
        return true
    }

    private fun prepareDirectPoseView() {
        remoteInterfaceOpen = false
        remoteOledPhase = RemoteOledPhase.HIDDEN
        if (connected && sendCommand("remote:ready_curpos")) {
            // The macro is defined to finish in CURRENT_POSITION with torque
            // enabled. The response handler can invalidate this optimistic
            // state if the firmware reports an error.
            motorEnabled = true
            renderMotorToggle()
        }
    }

    private fun scheduleJointPoseSend(command: String) {
        pendingJointPoseCommand = command
        jointPoseHandler.removeCallbacks(jointPoseSendRunnable)
        val now = SystemClock.elapsedRealtime()
        val wait = (100L - (now - lastJointPoseSentAt)).coerceAtLeast(0L)
        jointPoseHandler.postDelayed(jointPoseSendRunnable, wait)
    }

    private fun cancelPendingJointPoseSend() {
        pendingJointPoseCommand = null
        jointPoseHandler.removeCallbacks(jointPoseSendRunnable)
    }

    private fun appendTerminalLine(line: String) {
        val output = findVisibleTextView(R.id.terminal_output) ?: return
        val previous = output.text.toString().let { if (it == "No terminal traffic yet") "" else it }
        output.text = listOf(previous, line).filter { it.isNotBlank() }.takeLast(80).joinToString("\n")
    }

    private fun findVisibleTextView(id: Int): TextView? =
        binding.screenContainer.findViewById(id)

    private fun renderConnection(state: BluetoothUiState) {
        connected = state.connected
        if (!state.connected) {
            bluetooth.setAssistLeaseActive(false)
            remoteInterfaceOpen = false
            remoteOledPhase = RemoteOledPhase.HIDDEN
            heartbeatAlive = false
            motorEnabled = null
            motorError = false
            remoteFocusedJoint = null
        }
        binding.headerStatus.text = when {
            state.connecting -> "CONNECTING"
            state.connected -> "CONNECTED"
            else -> "NOT CONNECTED"
        }
        binding.headerStatus.setTextColor(ContextCompat.getColor(this, when {
            state.connected -> R.color.status_connected
            state.connecting -> R.color.status_connecting
            else -> R.color.status_disconnected
        }))
        binding.homeButton.visibility = if (state.connected) View.VISIBLE else View.INVISIBLE
        binding.homeButton.isEnabled = state.connected
        renderMotorToggle()
        binding.deviceIndicatorButton.text = if (state.connected) {
            state.deviceName ?: "Connected"
        } else {
            "Devices"
        }
        if (currentScreen == Screen.REMOTE) updateRemoteStatus(binding.screenContainer)
        state.error?.let { toast(it) }
    }

    /**
     * Converts firmware motor replies into one app-level aggregate state.
     * A mixed fleet is treated as not fully enabled, which makes the tray
     * action an enable-all affordance instead of accidentally disabling the
     * remaining powered motors.
     */
    private fun parseMotorState(message: String?): Boolean? {
        if (message.isNullOrBlank()) return null
        val normalized = message.replace('\r', '\n')
        val enabledValues = Regex("enabled\\s*:\\s*(true|false)", RegexOption.IGNORE_CASE)
            .findAll(normalized)
            .map { it.groupValues[1].equals("true", ignoreCase = true) }
            .toList()
        if (enabledValues.isNotEmpty()) return enabledValues.all { it }

        return when {
            Regex("\\bmotors?\\s+enabled\\b", RegexOption.IGNORE_CASE).containsMatchIn(normalized) -> true
            Regex("\\bmotors?\\s+disabled\\b", RegexOption.IGNORE_CASE).containsMatchIn(normalized) -> false
            Regex("\\bremote\\s+ready_curpos\\b", RegexOption.IGNORE_CASE).containsMatchIn(normalized) &&
                normalized.startsWith("OK:", ignoreCase = true) -> true
            Regex("\\bmotors?\\s+reset\\b", RegexOption.IGNORE_CASE).containsMatchIn(normalized) -> false
            normalized.startsWith("ERROR: remote ready_curpos", ignoreCase = true) -> null
            else -> null
        }
    }

    private fun renderMotorToggle() {
        val button = binding.motorToggleButton
        button.visibility = if (connected) View.VISIBLE else View.INVISIBLE
        button.isEnabled = connected
        button.contentDescription = when (motorEnabled) {
            true -> if (motorError) "Motor error; reset motors" else "Disable motors"
            false -> if (motorError) "Motor error; reset motors" else "Enable motors"
            null -> if (motorError) "Motor error; reset motors" else "Set motor power"
        }
        val tint = when {
            !connected -> R.color.muted_ink
            motorError -> R.color.accent
            motorEnabled == true -> R.color.motor_on_blue
            else -> R.color.motor_off_tint
        }
        button.imageTintList = ColorStateList.valueOf(ContextCompat.getColor(this, tint))
    }

    /** Recognize only explicit motor-fault signals, not generic command errors. */
    private fun parseMotorError(message: String?): Boolean? {
        if (message.isNullOrBlank()) return null
        val normalized = message.replace('\r', '\n')
        val failureCount = Regex("\\bfailed\\s*=\\s*([1-9][0-9]*)\\b", RegexOption.IGNORE_CASE)
            .find(normalized)
            ?.groupValues
            ?.getOrNull(1)
        if (failureCount != null) return true
        if (Regex("\\b(?:hardware[_ ]error|motor[_ ]error|error status|motor reset rejected)\\b", RegexOption.IGNORE_CASE)
                .containsMatchIn(normalized)) return true
        if (normalized.startsWith("OK: remote ready_curpos", ignoreCase = true) ||
            normalized.startsWith("OK: motors reset", ignoreCase = true)) return false
        return null
    }

    private fun showFirmwareInfo() {
        val report = firmwareInfo
        AlertDialog.Builder(this)
            .setTitle("Firmware information")
            .setMessage(report ?: "No firmware info has been received yet.")
            .setPositiveButton("Close", null)
            .apply {
                if (connected) {
                    setNeutralButton("Refresh") { _, _ ->
                        if (!bluetooth.requestDeviceInfo()) toast("Firmware info could not be requested")
                    }
                }
            }
            .show()
    }

    private fun openDeviceControls() {
        if (!bluetooth.isBluetoothAvailable()) {
            toast("This Android device does not provide Bluetooth")
            return
        }
        if (!hasBluetoothPermission()) {
            permissionsLauncher.launch(requiredPermissions())
            return
        }
        if (!bluetooth.isBluetoothEnabled()) {
            enableBluetoothLauncher.launch(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE))
            return
        }
        val current = bluetooth.state.value
        if (current?.connected == true) {
            AlertDialog.Builder(this)
                .setTitle(current.deviceName ?: "Connected device")
                .setMessage(
                    "Bluetooth serial is active.\n" +
                        if (firmwareInfo.isNullOrBlank()) "Firmware info: waiting" else "Firmware info: available"
                )
                .setNegativeButton("Close", null)
                .setNeutralButton("Firmware info") { _, _ -> showFirmwareInfo() }
                .setPositiveButton("Disconnect") { _, _ -> bluetooth.disconnect() }
                .show()
        } else {
            showDevicePicker()
        }
    }

    @Suppress("MissingPermission")
    private fun showDevicePicker() {
        val devices = bluetooth.pairedDevices()
        if (devices.isEmpty()) {
            AlertDialog.Builder(this)
                .setTitle("No paired Bluetooth devices")
                .setMessage("Pair the HC-05 or compatible serial module in Android Settings, then return here.")
                .setNegativeButton("Close", null)
                .setPositiveButton("Bluetooth settings") { _, _ -> startActivity(Intent(Settings.ACTION_BLUETOOTH_SETTINGS)) }
                .show()
            return
        }
        val dialogView = layoutInflater.inflate(R.layout.dialog_device_picker, null)
        val deviceList = dialogView.findViewById<LinearLayout>(R.id.device_list)
        val dialog = AlertDialog.Builder(this)
            .setView(dialogView)
            .create()

        devices.forEach { device ->
            val row = layoutInflater.inflate(R.layout.item_bluetooth_device, deviceList, false)
            row.findViewById<TextView>(R.id.device_name).text = device.name ?: "Unnamed device"
            row.findViewById<TextView>(R.id.device_address).text = device.address
            row.setOnClickListener {
                dialog.dismiss()
                bluetooth.connect(device)
            }
            deviceList.addView(row)
        }

        dialogView.findViewById<View>(R.id.device_picker_cancel).setOnClickListener {
            dialog.dismiss()
        }
        dialog.setOnShowListener {
            dialog.window?.setBackgroundDrawable(ColorDrawable(Color.TRANSPARENT))
        }
        dialog.show()
    }

    private fun hasBluetoothPermission(): Boolean = Build.VERSION.SDK_INT < Build.VERSION_CODES.S ||
        ContextCompat.checkSelfPermission(this, Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED

    private fun requiredPermissions(): Array<String> = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        arrayOf(Manifest.permission.BLUETOOTH_CONNECT, Manifest.permission.BLUETOOTH_SCAN)
    } else emptyArray()

    private fun toast(message: String) = Toast.makeText(this, message, Toast.LENGTH_SHORT).show()

    override fun onDestroy() {
        bluetooth.close()
        super.onDestroy()
    }
}
