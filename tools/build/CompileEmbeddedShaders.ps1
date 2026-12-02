param(
    [switch]$Check,
    [string]$Compiler,
    [string]$SourceRoot = (Join-Path $PSScriptRoot '../..'),
    [string]$OutputDirectory
)
$ErrorActionPreference = 'Stop'
$SourceRoot = [IO.Path]::GetFullPath($SourceRoot)
$headerPath = Join-Path $SourceRoot 'inc/EcstasyDataE.hpp'
$manifestPath = Join-Path $SourceRoot 'cmake/EmbeddedShaderManifest.json'
$source = [IO.File]::ReadAllText($headerPath)
$lf = [string][char]10
function TextHash([string]$text) {
    $sha = [Security.Cryptography.SHA256]::Create()
    try { return ([BitConverter]::ToString($sha.ComputeHash([Text.Encoding]::UTF8.GetBytes($text)))).Replace('-', '').ToLowerInvariant() }
    finally { $sha.Dispose() }
}
function BytesHash([byte[]]$bytes) {
    $sha = [Security.Cryptography.SHA256]::Create()
    try { return ([BitConverter]::ToString($sha.ComputeHash($bytes))).Replace('-', '').ToLowerInvariant() }
    finally { $sha.Dispose() }
}
function ShaderText([string]$stage) {
    $match = [regex]::Match($source, 'constexpr char vulkan' + $stage + 'GLSL\[\]=R"glsl\((.*?)\)glsl";', 'Singleline')
    if (!$match.Success) { throw "Missing $stage GLSL source" }
    # Adjacent raw literals keep each MSVC token below its source limit.
    # Join their contents exactly as the C++ compiler does, without changing
    # the maintained GLSL bytes or requiring another shader regeneration.
    return [regex]::Replace($match.Groups[1].Value, '\)glsl"\s*R"glsl\(', '').Replace(([string][char]13), '')
}
function WordsText([string]$symbol) {
    $match = [regex]::Match($source, 'constexpr std::uint32_t ' + $symbol + '\[\]=\{(.*?)\};', 'Singleline')
    if (!$match.Success) { throw "Missing embedded shader $symbol" }
    return [regex]::Replace($match.Groups[1].Value, '\s', '')
}
function WriteChanged([string]$path, [string]$text) {
    if (!(Test-Path -LiteralPath $path) -or [IO.File]::ReadAllText($path) -cne $text) {
        [IO.File]::WriteAllText($path, $text, [Text.UTF8Encoding]::new($false))
    }
}
$stages = [ordered]@{ Vertex = (ShaderText 'Vertex'); Fragment = (ShaderText 'Fragment'); TrackVertex = (ShaderText 'TrackVertex'); TrackFragment = (ShaderText 'TrackFragment') }
$variants = @(
    @('vulkanTrackVertexSPIRV', 'TrackVertex', 'vert', 'vulkan1.0', ''),
    @('vulkanTrackFragmentSPIRV', 'TrackFragment', 'frag', 'vulkan1.0', ''),
    @('vulkanParticleVertexSPIRV', 'Vertex', 'vert', 'vulkan1.1', 'NATIVE_PARTICLES=1'),
    @('vulkanBatchVertexSPIRV', 'Vertex', 'vert', 'vulkan1.2', 'BATCHED_TEXTURES=1'),
    @('vulkanBatchFragmentSPIRV', 'Fragment', 'frag', 'vulkan1.2', 'BATCHED_TEXTURES=1'),
    @('vulkanVertexSPIRV', 'Vertex', 'vert', 'vulkan1.0', ''),
    @('vulkanFragmentSPIRV', 'Fragment', 'frag', 'vulkan1.0', ''),
    @('vulkanScreenLinearFragmentSPIRV', 'Fragment', 'frag', 'vulkan1.0', 'SCREEN_LINEAR_COLOR=1')
)
if ($Check) {
    $manifest = Get-Content -Raw -LiteralPath $manifestPath | ConvertFrom-Json
    if ($manifest.schema -ne 1 -or $manifest.shaders.Count -ne $variants.Count) { throw 'Invalid embedded shader manifest' }
    foreach ($stage in $stages.Keys) {
        if ((TextHash $stages[$stage]) -ne $manifest.sources.$stage) { throw "Stale $stage embedded Vulkan shader; run tools/build/CompileEmbeddedShaders.ps1 with glslang" }
    }
    foreach ($variant in $variants) {
        $entry = @($manifest.shaders | Where-Object { $_.symbol -eq $variant[0] })
        if ($entry.Count -ne 1 -or $entry[0].stage -ne $variant[2] -or $entry[0].target -ne $variant[3] -or $entry[0].define -ne $variant[4] -or
            (TextHash (WordsText $variant[0])) -ne $entry[0].words_sha256) { throw "Stale or mismatched embedded shader $($variant[0])" }
    }
    Write-Output 'PASS embedded_vulkan_shaders variants=8 source_hashes=1 word_hashes=1'
    exit 0
}
if (!$Compiler) {
    foreach ($name in @('glslangValidator', 'glslang')) {
        $found = Get-Command $name -ErrorAction SilentlyContinue
        if ($found) { $Compiler = $found.Source; break }
        if ($env:VULKAN_SDK) {
            $candidate = Join-Path $env:VULKAN_SDK ('Bin/' + $name + '.exe')
            if (Test-Path -LiteralPath $candidate) { $Compiler = $candidate; break }
        }
    }
}
if (!$Compiler) { throw 'glslang is required only for regeneration. Pass -Compiler <glslang executable> or set VULKAN_SDK.' }
if (!$OutputDirectory) { $OutputDirectory = Join-Path ([IO.Path]::GetTempPath()) 'NFSHP2EmbeddedShaders' }
$null = [IO.Directory]::CreateDirectory($OutputDirectory)
$manifest = [ordered]@{ schema = 1; compiler = ((& $Compiler --version | Out-String).Trim()); sources = [ordered]@{}; shaders = @() }
if ($LASTEXITCODE) { throw 'Cannot query glslang version' }
foreach ($stage in $stages.Keys) { $manifest.sources[$stage] = TextHash $stages[$stage] }
foreach ($variant in $variants) {
    $symbol, $stage, $suffix, $target, $define = $variant
    $inputPath = Join-Path $OutputDirectory ($symbol + '.' + $suffix)
    $binaryPath = Join-Path $OutputDirectory ($symbol + '.spv')
    [IO.File]::WriteAllText($inputPath, $stages[$stage], [Text.UTF8Encoding]::new($false))
    $arguments = @('-V', '--target-env', $target, '-S', $suffix, '-o', $binaryPath, $inputPath)
    if ($define) { $arguments += '-D' + $define }
    & $Compiler @arguments
    if ($LASTEXITCODE) { throw "Shader compilation failed: $symbol" }
    $bytes = [IO.File]::ReadAllBytes($binaryPath)
    if ($bytes.Length -lt 20 -or $bytes.Length % 4 -ne 0 -or [BitConverter]::ToUInt32($bytes, 0) -ne 0x07230203) { throw "Invalid SPIR-V output: $symbol" }
    $words = @(); $rows = @()
    for ($offset = 0; $offset -lt $bytes.Length; $offset += 4) { $words += '0x{0:x8}u' -f [BitConverter]::ToUInt32($bytes, $offset) }
    for ($offset = 0; $offset -lt $words.Count; $offset += 8) { $rows += '    ' + ($words[$offset..([Math]::Min($offset + 7, $words.Count - 1))] -join ',') + ',' }
    $replacement = 'constexpr std::uint32_t ' + $symbol + '[]={' + $lf + ($rows -join $lf) + $lf + '};'
    $source = [regex]::Replace($source, 'constexpr std::uint32_t ' + $symbol + '\[\]=\{.*?\};', $replacement, 'Singleline')
    $manifest.shaders += [ordered]@{ symbol = $symbol; stage = $suffix; target = $target; define = $define; words = $words.Count; words_sha256 = (TextHash (($words -join ',') + ',')); spirv_sha256 = (BytesHash $bytes) }
}
# Publish only after every variant compiled successfully. Normal builds need
# neither the shader compiler nor its SDK; they check this source manifest.
WriteChanged $headerPath $source
WriteChanged $manifestPath (($manifest | ConvertTo-Json -Depth 6).Replace(([string][char]13), '') + $lf)
Write-Output 'PASS generated_embedded_vulkan_shaders variants=8'
