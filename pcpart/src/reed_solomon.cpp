#include "optical_link/reed_solomon.hpp"
#include <algorithm>

namespace optical_link {
namespace {

struct Field {
    std::array<Byte, 510> exp{};
    std::array<Byte, 256> log{};

    constexpr Field() {
        unsigned value = 1;
        for (std::size_t i = 0; i < 255; ++i) {
            exp[i] = static_cast<Byte>(value);
            log[value] = static_cast<Byte>(i);
            value <<= 1;
            if ((value & 0x100U) != 0) value ^= 0x11DU;
        }
        for (std::size_t i = 255; i < exp.size(); ++i) exp[i] = exp[i - 255];
    }
    [[nodiscard]] constexpr Byte mul(Byte a, Byte b) const noexcept {
        return a == 0 || b == 0 ? 0 : exp[static_cast<std::size_t>(log[a]) + log[b]];
    }
    // All callers establish b != 0 before division.
    [[nodiscard]] constexpr Byte div(Byte a, Byte b) const noexcept {
        return a == 0 ? 0 : exp[static_cast<std::size_t>(log[a]) + 255 - log[b]];
    }
};

constexpr Field gf;
using Polynomial = std::array<Byte, kParitySize + 1>;

constexpr Polynomial make_generator() {
    Polynomial g{};
    g[0] = 1;
    // Descending coefficients, multiply by (x + alpha^root).
    for (std::size_t root = 0; root < kParitySize; ++root) {
        Polynomial next{};
        for (std::size_t i = 0; i <= root; ++i) {
            next[i] ^= g[i];
            next[i + 1] ^= gf.mul(g[i], gf.exp[root]);
        }
        g = next;
    }
    return g;
}
constexpr auto generator = make_generator();
using Syndromes = std::array<Byte, kParitySize>;

Syndromes syndromes(const Codeword& word) noexcept {
    Syndromes result{};
    for (std::size_t i = 0; i < result.size(); ++i) {
        for (Byte symbol : word) result[i] = gf.mul(result[i], gf.exp[i]) ^ symbol;
    }
    return result;
}

bool all_zero(const Syndromes& values) noexcept {
    return std::all_of(values.begin(), values.end(), [](Byte b) { return b == 0; });
}

RsDecodeResult success(const Codeword& word, std::size_t corrections) noexcept {
    Block block{};
    std::copy_n(word.begin(), kBlockSize, block.begin());
    return {block, corrections, RsError::none};
}
RsDecodeResult failure() noexcept { return {std::nullopt, 0, RsError::uncorrectable}; }

} // namespace

Codeword ReedSolomon::encode(const Block& block) noexcept {
    Codeword remainder{};
    std::copy(block.begin(), block.end(), remainder.begin());
    for (std::size_t i = 0; i < kBlockSize; ++i) {
        const Byte coefficient = remainder[i];
        for (std::size_t j = 1; j <= kParitySize; ++j) {
            remainder[i + j] ^= gf.mul(generator[j], coefficient);
        }
    }
    // Restore systematic data; the last 32 bytes contain the division remainder.
    std::copy(block.begin(), block.end(), remainder.begin());
    return remainder;
}

RsDecodeResult ReedSolomon::decode(std::span<const Byte> codeword) noexcept {
    if (codeword.size() != kCodewordSize) return {std::nullopt, 0, RsError::invalid_size};
    Codeword word{};
    std::copy(codeword.begin(), codeword.end(), word.begin());
    const auto s = syndromes(word);
    if (all_zero(s)) return success(word, 0);

    // Berlekamp-Massey. Locator coefficients are ascending in powers of z.
    Polynomial locator{};
    Polynomial previous{};
    locator[0] = previous[0] = 1;
    std::size_t degree = 0;
    std::size_t shift = 1;
    Byte last_discrepancy = 1;
    for (std::size_t n = 0; n < s.size(); ++n) {
        Byte discrepancy = s[n];
        for (std::size_t i = 1; i <= degree; ++i) {
            discrepancy ^= gf.mul(locator[i], s[n - i]);
        }
        if (discrepancy == 0) {
            ++shift;
            continue;
        }
        const auto saved = locator;
        const Byte scale = gf.div(discrepancy, last_discrepancy);
        for (std::size_t i = 0; i + shift < locator.size(); ++i) {
            locator[i + shift] ^= gf.mul(scale, previous[i]);
        }
        if (2 * degree <= n) {
            degree = n + 1 - degree;
            previous = saved;
            last_discrepancy = discrepancy;
            shift = 1;
        } else {
            ++shift;
        }
    }
    if (degree == 0 || degree > kMaxCorrectableSymbols) return failure();

    // Chien search: an error at pos contributes X=alpha^(254-pos).
    std::array<std::size_t, kMaxCorrectableSymbols> positions{};
    std::array<Byte, kMaxCorrectableSymbols> locations{};
    std::size_t count = 0;
    for (std::size_t pos = 0; pos < kCodewordSize; ++pos) {
        const std::size_t exponent = kCodewordSize - 1 - pos;
        const Byte inverse_x = gf.exp[255 - exponent];
        Byte value = locator[degree];
        for (std::size_t i = degree; i > 0; --i) value = gf.mul(value, inverse_x) ^ locator[i - 1];
        if (value == 0) {
            if (count == degree) return failure();
            positions[count] = pos;
            locations[count] = gf.exp[exponent];
            ++count;
        }
    }
    if (count != degree) return failure();

    // Solve S_j = sum(e_i * X_i^j), j=0..count-1, by Gaussian elimination.
    // At t<=16 this small Vandermonde system keeps magnitude recovery explicit.
    std::array<std::array<Byte, kMaxCorrectableSymbols + 1>, kMaxCorrectableSymbols> matrix{};
    for (std::size_t col = 0; col < count; ++col) {
        Byte power = 1;
        for (std::size_t row = 0; row < count; ++row) {
            matrix[row][col] = power;
            power = gf.mul(power, locations[col]);
        }
    }
    for (std::size_t row = 0; row < count; ++row) matrix[row][count] = s[row];
    for (std::size_t col = 0; col < count; ++col) {
        std::size_t pivot = col;
        while (pivot < count && matrix[pivot][col] == 0) ++pivot;
        if (pivot == count) return failure();
        std::swap(matrix[col], matrix[pivot]);
        const Byte divisor = matrix[col][col];
        for (std::size_t j = col; j <= count; ++j) matrix[col][j] = gf.div(matrix[col][j], divisor);
        for (std::size_t row = 0; row < count; ++row) {
            if (row == col) continue;
            const Byte factor = matrix[row][col];
            for (std::size_t j = col; j <= count; ++j) matrix[row][j] ^= gf.mul(factor, matrix[col][j]);
        }
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (matrix[i][count] == 0) return failure();
        word[positions[i]] ^= matrix[i][count];
    }
    if (!all_zero(syndromes(word))) return failure();
    return success(word, count);
}

} // namespace optical_link
