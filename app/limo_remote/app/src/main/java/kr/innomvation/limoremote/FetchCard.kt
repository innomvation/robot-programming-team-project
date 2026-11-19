package kr.innomvation.limoremote

import android.graphics.BitmapFactory
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

private val SEL = Color(0xFFFF9F43)   // 고른 물체 상자

/**
 * 물체 골라 배달: 팔이 찍은 식기함 사진 + 상자, 밑에 물체 목록. 물체를 누르고 "N번 테이블로" 를 누르면 /ts/fetch.
 * 팔이 안 닿는 물체(reach.ok=false)는 회색으로 두고 못 고르게 한다.
 */
@Composable
fun FetchCard(objs: ArmObjects, photo: Pair<String, ByteArray>?, fetch: FetchStatus?, connected: Boolean, tables: List<Int>,
              onScan: () -> Unit, onFetch: (ArmObject, Int) -> Unit) {
    val cs = MaterialTheme.colorScheme
    val list = objs.objects.filter { it.pickable }
    var selId by remember { mutableStateOf<String?>(null) }
    val sel = list.firstOrNull { it.id == selId }
    val busy = fetch?.busy == true || fetch?.state == "sent"
    val bmp = remember(photo?.second) { photo?.second?.let { BitmapFactory.decodeByteArray(it, 0, it.size)?.asImageBitmap() } }
    val measurer = rememberTextMeasurer()
    val names = objs.objects.associate { it.id to it.name }

    SectionCardPublic("물체 골라 배달", trailing = {
        OutlinedButton(onClick = onScan, enabled = connected && !busy) { Text("새로 찍기", fontSize = 13.sp) }
    }) {
        // 진행 한 줄
        fetch?.let { f ->
            val bad = f.state == "failed" || f.state == "rejected"
            Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp))
                .background((if (bad) Palette.Stop else if (f.state == "done") Palette.Ok else Palette.Running).copy(alpha = 0.16f))
                .padding(horizontal = 12.dp, vertical = 8.dp)) {
                Text(if (f.state == "sent") "보냄 · 답을 기다려요" else f.text { names[it] ?: it }, fontSize = 14.sp, fontWeight = FontWeight.SemiBold,
                    color = if (bad) Palette.Stop else cs.onSurface)
                if (f.busy || f.state == "sent") LinearProgressIndicator(Modifier.fillMaxWidth().padding(top = 6.dp))
            }
        }
        // 사진 + 상자 (사진 이름이 같은 물체만)
        if (bmp == null) {
            Text("아직 식기함 사진이 없어요. '새로 찍기'를 누르면 팔이 식기함을 찍습니다 (약 15초).", fontSize = 13.sp, color = cs.onSurfaceVariant)
        } else {
            val onPhoto = list.filter { it.box != null && (it.photo.isEmpty() || it.photo == photo!!.first) }
            Box(Modifier.fillMaxWidth().aspectRatio(bmp.width.toFloat() / bmp.height).clip(MaterialTheme.shapes.medium)) {
                Image(bmp, "식기함 사진", Modifier.fillMaxSize(), contentScale = ContentScale.FillBounds)
                Canvas(Modifier.fillMaxSize().pointerInput(onPhoto) {
                    detectTapGestures { off ->
                        val sx = size.width.toFloat() / bmp.width; val sy = size.height.toFloat() / bmp.height
                        onPhoto.filter { o -> val b = o.box!!; off.x in b[0] * sx..b[2] * sx && off.y in b[1] * sy..b[3] * sy }
                            .minByOrNull { val b = it.box!!; (b[2] - b[0]) * (b[3] - b[1]) }   // 겹치면 작은 상자
                            ?.let { if (it.reachOk != false) selId = it.id }
                    }
                }) {
                    val sx = size.width / bmp.width; val sy = size.height / bmp.height
                    onPhoto.forEach { o ->
                        val b = o.box!!
                        val col = when { o.id == selId -> SEL; o.reachOk == false -> Color(0xFF9E9E9E); else -> Palette.Ok }
                        val tl = Offset(b[0] * sx, b[1] * sy)
                        drawRect(col, tl, Size((b[2] - b[0]) * sx, (b[3] - b[1]) * sy), style = Stroke(if (o.id == selId) 4.dp.toPx() else 2.dp.toPx()))
                        val t = measurer.measure(o.name, TextStyle(color = Color.White, fontSize = 11.sp, fontWeight = FontWeight.Bold))
                        drawRect(col, tl, Size(t.size.width + 8.dp.toPx(), t.size.height.toFloat()))
                        drawText(t, topLeft = tl + Offset(4.dp.toPx(), 0f))
                    }
                }
            }
        }
        // 목록
        if (list.isEmpty() && bmp != null) Text("식기함에서 집을 물체를 못 찾았어요", fontSize = 13.sp, color = cs.onSurfaceVariant)
        list.forEach { o ->
            val far = o.reachOk == false
            val on = o.id == selId
            Row(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp))
                .then(if (on) Modifier.border(2.dp, SEL, RoundedCornerShape(10.dp)) else Modifier)
                .background(cs.surfaceVariant.copy(alpha = if (far) 0.25f else 0.6f))
                .clickable(enabled = !far) { selId = o.id }.padding(horizontal = 12.dp, vertical = 10.dp),
                verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text(o.name, fontSize = 16.sp, fontWeight = FontWeight.Bold, color = if (far) cs.onSurfaceVariant else cs.onSurface)
                    Text("${o.id} · 확신 ${(o.conf * 100).toInt()}%", fontSize = 12.sp, color = cs.onSurfaceVariant)
                }
                Text(if (far) "지금 자리에서 안 닿음" + (o.alongX?.let { " (%+.2f m)".format(it) } ?: "") else if (on) "골랐음" else "집을 수 있음",
                    fontSize = 12.sp, fontWeight = FontWeight.SemiBold, color = if (far) cs.onSurfaceVariant else if (on) SEL else Palette.Ok)
            }
        }
        // 보내기
        val tabs = tables.ifEmpty { (1..Topics.MAX_TABLE).toList() }
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            tabs.forEach { n ->
                Button(onClick = { sel?.let { onFetch(it, n) } }, enabled = connected && sel != null && !busy,
                    modifier = Modifier.weight(1f).height(52.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = Palette.Accent)) {
                    Text("${n}번 테이블로", fontSize = 16.sp, fontWeight = FontWeight.Bold)
                }
            }
        }
        Text(when {
            !connected -> "LIMO 와 연결되면 보낼 수 있어요"
            busy -> "지금 하는 일이 끝나면 보낼 수 있어요"
            sel == null -> "사진이나 목록에서 물체를 하나 고르세요"
            else -> "${sel.name}을(를) 집어 고른 테이블에 놓습니다. 멈추려면 비상 정지"
        }, fontSize = 12.sp, color = cs.onSurfaceVariant)
    }
}
