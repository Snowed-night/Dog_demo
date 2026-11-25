# 用 Windows 中文离线语音识别器把 WAV 或麦克风输入转换为取物指令。
param(
    [Parameter(Mandatory)] [string] $Output,
    [string] $Audio,
    [switch] $MakeDemoAudio
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Speech
if ($MakeDemoAudio) {
    if (-not $Audio) { throw 'Specify the WAV path with -Audio.' }
    $speaker = [System.Speech.Synthesis.SpeechSynthesizer]::new()
    try {
        $speaker.SelectVoice('Microsoft Huihui Desktop')
        $speaker.Rate = -1
        $speaker.SetOutputToWaveFile($Audio)
        $speaker.Speak('去厨房拿水瓶。')
    } finally { $speaker.Dispose() }
}

$culture = [Globalization.CultureInfo]::GetCultureInfo('zh-CN')
$recognizer = [System.Speech.Recognition.SpeechRecognitionEngine]::new($culture)
try {
    $commands = [System.Speech.Recognition.Choices]::new()
    $commands.Add([string[]]@('去厨房拿水瓶', '去厨房拿水瓶然后带回来', '帮我拿一瓶水'))
    $builder = [System.Speech.Recognition.GrammarBuilder]::new()
    $builder.Culture = $culture
    $builder.Append($commands)
    $recognizer.LoadGrammar([System.Speech.Recognition.Grammar]::new($builder))
    if ($Audio) { $recognizer.SetInputToWaveFile($Audio) }
    else { $recognizer.SetInputToDefaultAudioDevice() }
    $result = $recognizer.Recognize([TimeSpan]::FromSeconds(8))
    if (-not $result -or $result.Confidence -lt .42) { throw 'No supported voice command was recognized.' }
    $mode = if ($MakeDemoAudio) { 'synthesized_wav' } elseif ($Audio) { 'wav' } else { 'microphone' }
    $record = [ordered]@{text=$result.Text; confidence=[double]$result.Confidence; source=$mode}
    [IO.File]::WriteAllText($Output, ($record | ConvertTo-Json), [Text.UTF8Encoding]::new($false))
    $record | ConvertTo-Json
} finally { $recognizer.Dispose() }
