// Kotlin (JVM) client for the myCobot blocksworld Thing, meant to sit under agent skills.
//
// Each suspend function returns when the robot has FINISHED (the firmware holds the HTTP response until
// then), so a skill is just: goTo(...), then grab() or release(). A failure comes back as ok = false with the
// robot's reason in `error` ("nothing to grab at bay2", "not holding a cube", "stopped", ...).
// The robot keeps no world model: which cube is where stays in the agent.
//
// Dependencies: kotlinx-coroutines-core (jdk8 module) and kotlinx-serialization-json; HTTP is java.net.http.
package cobot

import java.net.URI
import java.net.http.HttpClient
import java.net.http.HttpRequest
import java.net.http.HttpResponse
import java.time.Duration
import kotlinx.coroutines.future.await
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.put

/** Places the firmware knows. Levels: 0 on the base; towers take 0..3, everything else only 0. */
enum class Place(val id: String) {
    BAY1("bay1"), BAY2("bay2"), BAY3("bay3"), BAY4("bay4"), BAY5("bay5"), BAY6("bay6"), BAY7("bay7"), BAY8("bay8"), BAY9("bay9"),
    T1("T1"), T2("T2"), T3("T3"), STATION("station"), HOME("home");
}

data class ActionResult(
    val ok: Boolean,
    val status: String,          // completed | failed | cancelled
    val error: String?,
    val output: JsonObject,
    val httpCode: Int,
)

class CobotThing(base: String) {
    private val base = base.trimEnd('/')
    private val http = HttpClient.newBuilder().connectTimeout(Duration.ofSeconds(5)).build()

    private suspend fun send(method: String, path: String, body: JsonElement? = null): Pair<Int, JsonObject?> {
        val req = HttpRequest.newBuilder(URI.create(base + path))
            .timeout(Duration.ofSeconds(200))
            .header("Content-Type", "application/json")
            .method(method, body?.let { HttpRequest.BodyPublishers.ofString(it.toString()) } ?: HttpRequest.BodyPublishers.noBody())
            .build()
        val res = http.sendAsync(req, HttpResponse.BodyHandlers.ofString()).await()
        val json = res.body().takeIf { it.isNotBlank() }?.let { Json.parseToJsonElement(it).jsonObject }
        return res.statusCode() to json
    }

    /** Invokes an action and suspends until the robot has finished it. */
    suspend fun invoke(action: String, input: JsonObject = JsonObject(emptyMap())): ActionResult {
        var (code, res) = send("POST", "/actions/$action", input)
        while (code == 202 && res != null) {                       // longer than the server's wait: long-poll
            val next = send("GET", "${res["href"]!!.jsonPrimitive.content}?wait=60")
            code = next.first
            res = next.second
        }
        val status = res?.get("status")?.jsonPrimitive?.contentOrNull ?: "failed"
        return ActionResult(
            ok = status == "completed",
            status = status,
            error = res?.get("error")?.jsonPrimitive?.contentOrNull,
            output = (res?.get("output") as? JsonObject) ?: JsonObject(emptyMap()),
            httpCode = code,
        )
    }

    // ---- the skills
    /** Travel and stop above [place] (above [level] on a tower). */
    suspend fun goTo(place: Place, level: Int = 0) =
        invoke("goTo", buildJsonObject { put("location", place.id); put("level", level) })

    /** Where the robot is: open, go down, close, come back up. */
    suspend fun grab() = invoke("grab")

    /** Where the robot is: go down, open, come back up. */
    suspend fun release() = invoke("release")

    /** At the station: returns the colour name ("red", ...) or null. */
    suspend fun readColor(): Pair<ActionResult, String?> {
        val r = invoke("readColor")
        return r to r.output["color"]?.jsonPrimitive?.contentOrNull
    }

    suspend fun setLed(r: Int, g: Int, b: Int) =
        invoke("setLed", buildJsonObject { put("r", r); put("g", g); put("b", b) })

    suspend fun stop() = invoke("stop")

    suspend fun status(): JsonObject? = send("GET", "/properties/status").second
}

// Example: move the cube in bay1 onto T1, reading its colour on the way.
//
// suspend fun main() {
//     val robot = CobotThing("http://mycobot.local")
//     robot.goTo(Place.BAY1)
//     if (!robot.grab().ok) return println("bay1 is empty")
//     robot.goTo(Place.STATION)
//     val (_, colour) = robot.readColor()
//     robot.goTo(Place.T1, level = 0)
//     robot.release()
//     println("$colour cube is now on T1")
// }
