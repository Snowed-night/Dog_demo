# 将仿真预先记录的事件转换为本机离线中文语音，并与录像对齐。
param(
    [Parameter(Mandatory)] [string] $Video,
    [Parameter(Mandatory)] [string] $Cues,
    [Parameter(Mandatory)] [string] $Output,
    [Parameter(Mandatory)] [string] $Scratch,
    [string] $RequestAudio
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Speech
$timestamps = ConvertFrom-Json -InputObject ([IO.File]::ReadAllText($Cues, [Text.Encoding]::UTF8))
$duration = [double]::Parse((& ffprobe -v error -show_entries format=duration -of 'csv=p=0' $Video), [Globalization.CultureInfo]::InvariantCulture)
New-Item -ItemType Directory -Path $Scratch -Force | Out-Null

$synthetic = [System.Speech.Synthesis.SpeechSynthesizer]::new()
$parts = [Collections.Generic.List[object]]::new()
try {
    for ($i = 0; $i -lt $timestamps.Count; $i++) {
        $cue = $timestamps[$i]
        $start = [double]$cue.video_time_s
        $next = if ($i + 1 -lt $timestamps.Count) { [double]$timestamps[$i + 1].video_time_s } else { $duration }
        $allowed = $next - $start - .035
        if ($allowed -lt .30) { continue }
        $wav = Join-Path $Scratch ('cue_{0:D2}.wav' -f $i)
        if ($cue.event -eq 'REQUEST' -and $RequestAudio) {
            $wav = $RequestAudio
        } else {
            $synthetic.SelectVoice('Microsoft Huihui Desktop')
            $synthetic.Rate = 0
            if ($cue.event -ne 'REQUEST') {
                try { $synthetic.SelectVoice('Microsoft Kangkang') } catch { $synthetic.SelectVoice('Microsoft Huihui Desktop') }
                $synthetic.Rate = 1
            }
            $synthetic.SetOutputToWaveFile($wav)
            $synthetic.Speak([string]$cue.text)
            $synthetic.SetOutputToNull()
        }
        $waveLength = [double]::Parse((& ffprobe -v error -show_entries format=duration -of 'csv=p=0' $wav), [Globalization.CultureInfo]::InvariantCulture)
        $parts.Add([pscustomobject]@{ audio_path=$wav; delay_ms=[int][math]::Round(1000 * $start); window_s=$allowed; tempo=[math]::Min(2.0,[math]::Max(1.0,$waveLength / $allowed)) })
    }
} finally {
    $synthetic.Dispose()
}

if ($parts.Count -eq 0) { throw 'No playable cues were synthesized' }
$arguments = @('-hide_banner', '-v', 'error', '-y', '-i', $Video)
$filters = @()
$labels = @()
$culture = [Globalization.CultureInfo]::InvariantCulture
for ($i = 0; $i -lt $parts.Count; $i++) {
    $part = $parts[$i]
    $arguments += @('-i', $part.audio_path)
    $filters += '[{0}:a]aresample=48000,atempo={1},atrim=duration={2},adelay={3}:all=1[v{4}]' -f ($i + 1), `
        $part.tempo.ToString('F4',$culture), $part.window_s.ToString('F4',$culture), $part.delay_ms, $i
    $labels += '[v{0}]' -f $i
}
$filters += ('{0}amix=inputs={1}:duration=longest:normalize=0,alimiter=limit=0.85,apad[voice]' -f ($labels -join ''), $parts.Count)
$arguments += @('-filter_complex', ($filters -join ';'), '-map', '0:v:0', '-map', '[voice]', '-c:v', 'copy',
                '-c:a', 'aac', '-b:a', '128k', '-shortest', '-movflags', '+faststart', $Output)
& ffmpeg @arguments
if ($LASTEXITCODE -ne 0) { throw "Voice mixing failed with code $LASTEXITCODE" }
Write-Output ('Rendered {0} voice cues' -f $parts.Count)
