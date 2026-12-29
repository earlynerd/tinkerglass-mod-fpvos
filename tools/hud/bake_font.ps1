# Bakes assets/hud_*.tgf (the .tgf layout of tinkerglass device/lib/ui/font/gen_font.py) from Chakra Petch.
Add-Type -AssemblyName System.Drawing
$dir = Join-Path $PSScriptRoot '..\..\service\hud_font'
$out_dir = Join-Path $PSScriptRoot '..\..\assets'
$fonts = [Drawing.Text.PrivateFontCollection]::new()
$fonts.AddFontFile((Resolve-Path (Join-Path $dir 'ChakraPetch-SemiBold.ttf')).Path)
$family = $fonts.Families[0]
$style = [Drawing.FontStyle]::Regular
foreach ($s in @(@('small', 30), @('mid', 44), @('label', 12), @('note', 17), @('row', 18), @('unit', 25), @('state', 38), @('big', 56), @('arena', 21), @('s19', 19), @('s20', 20), @('s23', 23), @('s36', 36))) {
    $name, $px = $s
    $em = $family.GetEmHeight($style)
    $ascent = [int][Math]::Ceiling($px * $family.GetCellAscent($style) / $em)
    $lineH = [int][Math]::Ceiling($px * $family.GetLineSpacing($style) / $em)
    $font = [Drawing.Font]::new($family, $px, $style, [Drawing.GraphicsUnit]::Pixel)
    $fmt = [Drawing.StringFormat]::new([Drawing.StringFormat]::GenericTypographic)
    $fmt.FormatFlags = $fmt.FormatFlags -bor [Drawing.StringFormatFlags]::MeasureTrailingSpaces
    $table = [IO.MemoryStream]::new(); $tw = [IO.BinaryWriter]::new($table)
    $data = [IO.MemoryStream]::new()
    $chars = @(32..126) + @(0x95, 0xB0)
    foreach ($cp in $chars) {
        $ch = [string][char]$(if ($cp -eq 0x95) { 0x2022 } else { $cp })   # 0x95: the bullet, as in Windows-1252
        $size = $px * 3
        $bmp = [Drawing.Bitmap]::new($size, $size)
        $g = [Drawing.Graphics]::FromImage($bmp)
        $g.Clear([Drawing.Color]::Black)
        $g.TextRenderingHint = [Drawing.Text.TextRenderingHint]::AntiAliasGridFit
        $g.DrawString($ch, $font, [Drawing.Brushes]::White, [single]$px, [single]$px, $fmt)
        $adv = [int][Math]::Round($g.MeasureString($ch, $font, [Drawing.PointF]::new(0, 0), $fmt).Width)
        $x0 = $size; $y0 = $size; $x1 = -1; $y1 = -1
        for ($y = 0; $y -lt $size; $y++) { for ($x = 0; $x -lt $size; $x++) {
            if ($bmp.GetPixel($x, $y).R -gt 0) {
                if ($x -lt $x0) { $x0 = $x }; if ($x -gt $x1) { $x1 = $x }
                if ($y -lt $y0) { $y0 = $y }; if ($y -gt $y1) { $y1 = $y } } } }
        $w = 0; $h = 0; $xo = 0; $yo = 0
        $off = [int]$data.Length
        if ($x1 -ge 0) {
            $w = $x1 - $x0 + 1; $h = $y1 - $y0 + 1; $xo = $x0 - $px; $yo = $y0 - $px
            for ($y = $y0; $y -le $y1; $y++) { for ($x = $x0; $x -le $x1; $x++) { $data.WriteByte($bmp.GetPixel($x, $y).R) } }
        }
        $tw.Write([uint32]$cp); $tw.Write([uint16]$w); $tw.Write([uint16]$h); $tw.Write([int16]$xo); $tw.Write([int16]$yo)
        $tw.Write([uint16]$adv); $tw.Write([uint16]0); $tw.Write([uint32]$off)
        $g.Dispose(); $bmp.Dispose()
    }
    $out = [IO.MemoryStream]::new(); $bw = [IO.BinaryWriter]::new($out)
    $bw.Write([Text.Encoding]::ASCII.GetBytes('TGF1'))
    $bw.Write([uint16]$px); $bw.Write([uint16]$lineH); $bw.Write([uint16]$ascent); $bw.Write([uint16]$chars.Count); $bw.Write([uint32]0)
    $bw.Write($table.ToArray()); $bw.Write($data.ToArray())
    # stored compressed: the HUD reads it through zlib
    $file = Join-Path (Resolve-Path $out_dir).Path "hud_$name.tgf"
    $gz = [IO.Compression.GZipStream]::new([IO.File]::Create($file), [IO.Compression.CompressionLevel]::SmallestSize)
    $gz.Write($out.ToArray(), 0, [int]$out.Length); $gz.Dispose()
    "hud_$name.tgf $($out.Length) bytes, $((Get-Item $file).Length) stored"
}
