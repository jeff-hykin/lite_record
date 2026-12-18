package com.dimensional.literecord

import org.json.JSONObject
import java.net.HttpURLConnection
import java.net.URL

class ApiError(message: String) : Exception(message)

// lite_record's HTTP API (src/web.rs). Blocking: call it off the main thread.
// The operator password rides in a header on every request; a 401 saying a password is needed asks for one and replays the request once.
class Api(
    val base: String,
    private val savedPassword: () -> String?,
    private val askPassword: (String) -> String?,
    private val passwordAccepted: (String) -> Unit,
) {
    private class Reply(val code: Int, val body: String)

    private fun send(method: String, path: String, body: String?, password: String?, readTimeoutMs: Int): Reply {
        val connection = URL(base + path).openConnection() as HttpURLConnection
        try {
            connection.connectTimeout = 4000
            connection.readTimeout = readTimeoutMs
            connection.requestMethod = method
            if (!password.isNullOrEmpty()) {
                connection.setRequestProperty(PASSWORD_HEADER, password)
            }
            if (body != null) {
                connection.doOutput = true
                connection.setRequestProperty("content-type", "application/json")
                connection.outputStream.use { it.write(body.toByteArray()) }
            }
            val code = connection.responseCode
            val stream = if (code >= 400) connection.errorStream else connection.inputStream
            return Reply(code, stream?.bufferedReader()?.use { it.readText() } ?: "")
        } finally {
            connection.disconnect()
        }
    }

    private fun wantsPassword(reply: Reply) =
        reply.code == 401 && runCatching { JSONObject(reply.body).optBoolean("password_required") }.getOrDefault(false)

    fun call(method: String, path: String, body: String? = null, readTimeoutMs: Int = 8000): String {
        var reply = send(method, path, body, savedPassword(), readTimeoutMs)
        if (wantsPassword(reply)) {
            val given = askPassword("This needs the recorder's operator password.") ?: throw ApiError("needs the operator password")
            reply = send(method, path, body, given, readTimeoutMs)
            if (!wantsPassword(reply)) {
                passwordAccepted(given)
            }
        }
        if (reply.code !in 200..299) {
            val message = runCatching { JSONObject(reply.body).optString("error") }.getOrNull()
            throw ApiError(if (message.isNullOrBlank()) "HTTP ${reply.code}" else message)
        }
        return reply.body
    }

    fun json(method: String, path: String, body: String? = null, readTimeoutMs: Int = 8000) = JSONObject(call(method, path, body, readTimeoutMs))

    fun status() = json("GET", "/api/status")

    fun recordings() = org.json.JSONArray(call("GET", "/api/recordings"))

    fun start() = json("POST", "/api/record/start", "{}")

    // finalising a large mcap takes a while
    fun stop() = json("POST", "/api/record/stop", "{}", readTimeoutMs = 120_000)

    // whether a password is set, and whether `password` is it
    fun access(password: String?): JSONObject {
        val reply = send("GET", "/api/access", null, password, 8000)
        if (reply.code !in 200..299) {
            throw ApiError("HTTP ${reply.code}")
        }
        return JSONObject(reply.body)
    }

    companion object {
        const val PASSWORD_HEADER = "x-lite-record-password"
    }
}
