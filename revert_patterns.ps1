$ErrorActionPreference = 'Stop'
Set-Location D:\UE\VoxelWorld

function Edit-File($path, [string[]]$pairs) {
    if ($pairs.Count % 2 -ne 0) { throw "pairs must be even" }
    $s = [IO.File]::ReadAllText($path).Replace("`r`n", "`n")
    for ($i = 0; $i -lt $pairs.Count; $i += 2) {
        $old = $pairs[$i].Replace("`r`n", "`n")
        $new = $pairs[$i + 1].Replace("`r`n", "`n")
        if (-not $s.Contains($old)) { throw "pattern not found in ${path}: $($old.Substring(0, [Math]::Min(70, $old.Length)))" }
        $s = $s.Replace($old, $new)
    }
    [IO.File]::WriteAllText($path, $s.Replace("`n", "`r`n"))
}

# 1) terrain.hpp 已在前一次运行中回落，这里无需处理

# 2) storage.cpp: TileQuant 回到每 chunk 的 64 项 tile 表
Edit-File 'src\storage.cpp' `
    "              const std::shared_ptr<TilePalette>& tiles,`n              const std::shared_ptr<PatternPalette>& patterns)" '              const std::shared_ptr<TilePalette>& tiles)' `
    "          tiles_(tiles ? tiles : std::make_shared<TilePalette>()),`n          patterns_(patterns ? patterns : std::make_shared<PatternPalette>()) {" '          tiles_(tiles ? tiles : std::make_shared<TilePalette>()) {' `
    '                PatternPattern table{};' '                Table table{};' `
    '                tags_[index] = tagData + patterns_->intern(table);' "                tags_[index] = tagData + std::uint32_t(tables_.size());`n                tables_.push_back(table);" `
    "        tags_.shrink_to_fit();`n        view_ = tiles_->view();`n        patternView_ = patterns_->view();" "        tags_.shrink_to_fit();`n        tables_.shrink_to_fit();`n        view_ = tiles_->view();" `
    '        const std::uint32_t entry = patternView_.block(tag - tagData)[tileOf(x, y, z)];' '        const std::uint32_t entry = tables_[tag - tagData][tileOf(x, y, z)];' `
    '        const std::size_t local = sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t);' "        const std::size_t local = sizeof(*this) + tags_.capacity() * sizeof(std::uint32_t)`n                                + tables_.capacity() * sizeof(Table);" `
    "        return local + (tiles_.use_count() == 1 ? tiles_->bytes() : 0)`n                     + (patterns_.use_count() == 1 ? patterns_->bytes() : 0);" '        return local + (tiles_.use_count() == 1 ? tiles_->bytes() : 0);' `
    '    using PatternPattern = PatternPalette::Payload;' '    using Table = std::array<std::uint32_t, tilesPerBlock>;' `
    "    std::vector<std::uint32_t> tags_;`n    std::shared_ptr<TilePalette> tiles_;`n    std::shared_ptr<PatternPalette> patterns_;`n    TilePalette::View view_;`n    PatternPalette::View patternView_;" "    std::vector<std::uint32_t> tags_;`n    std::vector<Table> tables_;`n    std::shared_ptr<TilePalette> tiles_;`n    TilePalette::View view_;" `
    '            if (count > 9) return std::make_unique<TileQuant>(count, values, spacing, tiles, patterns);' '            if (count > 9) return std::make_unique<TileQuant>(count, values, spacing, tiles);' `
    "                                     const std::shared_ptr<TilePalette>& tiles,`n                                     const std::shared_ptr<PatternPalette>& patterns) {" '                                     const std::shared_ptr<TilePalette>& tiles) {'

# 3) terrain.cpp
Edit-File 'src\terrain.cpp' `
    "                                  const std::shared_ptr<TilePalette>& tiles,`n                                  const std::shared_ptr<PatternPalette>& patterns) {" '                                  const std::shared_ptr<TilePalette>& tiles) {' `
    'makeStorage(method, count, {value}, morton, chunk->spacing, box.lo, palette, tiles, patterns);' 'makeStorage(method, count, {value}, morton, chunk->spacing, box.lo, palette, tiles);' `
    'makeStorage(method, count, samples, morton, chunk->spacing, box.lo, palette, tiles, patterns);' 'makeStorage(method, count, samples, morton, chunk->spacing, box.lo, palette, tiles);'

# 4) world.hpp / world.cpp
Edit-File 'src\world.hpp' `
    "    std::shared_ptr<TilePalette> tilePalette_;`n    std::shared_ptr<PatternPalette> patternPalette_;" '    std::shared_ptr<TilePalette> tilePalette_;'

Edit-File 'src\world.cpp' `
    "      tilePalette_(std::make_shared<TilePalette>()),`n      patternPalette_(std::make_shared<PatternPalette>())," '      tilePalette_(std::make_shared<TilePalette>()),' `
    'samplingEpoch, quantPalette_, tilePalette_, patternPalette_);' 'samplingEpoch, quantPalette_, tilePalette_);' `
    '    if (method_ == Method::TileQuant) return tilePalette_->bytes() + patternPalette_->bytes();' '    if (method_ == Method::TileQuant) return tilePalette_->bytes();' `
    '    if (method_ == Method::TileQuant) return tilePalette_->blockCount() + patternPalette_->blockCount();' '    if (method_ == Method::TileQuant) return tilePalette_->blockCount();' `
    "    if (method_ == Method::TileQuant) return tilePalette_->blockCount() + tilePalette_->dedupHits()`n                                                    + patternPalette_->blockCount() + patternPalette_->dedupHits();" '    if (method_ == Method::TileQuant) return tilePalette_->blockCount() + tilePalette_->dedupHits();'

# 5) main.cpp 自检
Edit-File 'src\main.cpp' `
    "    auto patterns = std::make_shared<PatternPalette>();`n    const auto dag = makeStorage(Method::TileQuant, side, values, false, 1.0, {}, {}, tiles, patterns);" '    const auto dag = makeStorage(Method::TileQuant, side, values, false, 1.0, {}, {}, tiles);' `
    '    const auto second = makeStorage(Method::TileQuant, side, values, false, 1.0, {}, {}, tiles, patterns);' '    const auto second = makeStorage(Method::TileQuant, side, values, false, 1.0, {}, {}, tiles);' `
    '    check(patterns->blockCount() != 0, "tilequant bricks intern their tile pattern");' '    // Brick tables live in the chunk in this backend; there is no shared pattern level.' `
    '    const std::size_t tilequantBytes = dag->bytes() + tiles->bytes() + patterns->bytes();' '    const std::size_t tilequantBytes = dag->bytes() + tiles->bytes();' `
    '              << tiles->bytes() + patterns->bytes() << " shared) vs quant " << quant->bytes()' '              << tiles->bytes() << " shared) vs quant " << quant->bytes()' `
    "              << `" unique tiles for `" << tiles->blockCount() + tiles->dedupHits() << `" tile references, `"`n              << patterns->blockCount() << `" unique patterns for `"`n              << patterns->blockCount() + patterns->dedupHits() << `" pattern references\n`";" "              << `" unique tiles for `" << tiles->blockCount() + tiles->dedupHits() << `" tile references\n`";"

'ok'
