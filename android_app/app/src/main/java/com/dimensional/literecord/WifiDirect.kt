package com.dimensional.literecord

import android.annotation.SuppressLint
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.net.wifi.p2p.WifiP2pConfig
import android.net.wifi.p2p.WifiP2pInfo
import android.net.wifi.p2p.WifiP2pManager
import android.os.Build
import android.os.Looper
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

// Joins the recorder's Wi-Fi Direct group as a P2P client, never as a normal Wi-Fi network (ported from dimensional-droid's DimosNativeModule).
// The phone's own Wi-Fi and mobile data stay its default network: the group's 192.168.49.x subnet is routed over the P2P interface on its own.
@SuppressLint("MissingPermission")
class WifiDirect(private val context: Context) {
    private val manager by lazy { context.getSystemService(Context.WIFI_P2P_SERVICE) as WifiP2pManager? }
    private var channel: WifiP2pManager.Channel? = null
    var joined = false
        private set

    private fun channel(): WifiP2pManager.Channel? {
        if (channel == null) {
            channel = manager?.initialize(context, Looper.getMainLooper(), null)
        }
        return channel
    }

    // Blocking (call off the main thread): returns the group owner's address once the group has formed with this phone in it
    fun join(ssid: String, passphrase: String, frequencyMhz: Int, timeoutMs: Long = 30_000): String? {
        val manager = manager ?: throw ApiError("This phone has no Wi-Fi Direct")
        val channel = channel() ?: throw ApiError("This phone has no Wi-Fi Direct")
        val done = CountDownLatch(1)
        var failure: String? = null
        var owner: String? = null

        fun settle(info: WifiP2pInfo?) {
            if (info?.groupFormed == true && !info.isGroupOwner) {
                owner = info.groupOwnerAddress?.hostAddress
                done.countDown()
            }
        }

        val receiver = object : BroadcastReceiver() {
            override fun onReceive(receiverContext: Context, intent: Intent) {
                manager.requestConnectionInfo(channel) { settle(it) }
            }
        }
        val filter = IntentFilter(WifiP2pManager.WIFI_P2P_CONNECTION_CHANGED_ACTION)
        if (Build.VERSION.SDK_INT >= 33) {
            context.registerReceiver(receiver, filter, Context.RECEIVER_NOT_EXPORTED)
        } else {
            context.registerReceiver(receiver, filter)
        }
        try {
            val builder = WifiP2pConfig.Builder().setNetworkName(ssid).setPassphrase(passphrase)
            if (frequencyMhz > 0) {
                builder.setGroupOperatingFrequency(frequencyMhz)
            }
            val config = builder.build()
            val connect = {
                manager.connect(channel, config, object : WifiP2pManager.ActionListener {
                    override fun onSuccess() {
                        manager.requestConnectionInfo(channel) { settle(it) }
                    }

                    override fun onFailure(reason: Int) {
                        failure = "Wi-Fi Direct join failed (${reasonText(reason)})"
                        done.countDown()
                    }
                })
            }
            // a phone is a client of one group at a time, so leave any first
            manager.removeGroup(channel, object : WifiP2pManager.ActionListener {
                override fun onSuccess() = connect()
                override fun onFailure(reason: Int) = connect()
            })
            if (!done.await(timeoutMs, TimeUnit.MILLISECONDS)) {
                manager.cancelConnect(channel, null)
                throw ApiError("Timed out joining $ssid")
            }
            failure?.let { throw ApiError(it) }
            joined = true
            return owner
        } finally {
            runCatching { context.unregisterReceiver(receiver) }
        }
    }

    fun leave() {
        val manager = manager ?: return
        val channel = channel() ?: return
        if (joined) {
            joined = false
            manager.removeGroup(channel, null)
        }
    }

    private fun reasonText(reason: Int) = when (reason) {
        WifiP2pManager.P2P_UNSUPPORTED -> "unsupported"
        WifiP2pManager.BUSY -> "busy"
        WifiP2pManager.ERROR -> "internal error"
        else -> "code $reason"
    }
}
