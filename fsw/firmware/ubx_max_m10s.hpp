#pragma once
#include <array>
#include <cstdint>
#include <cstring>

namespace bneat::drivers {

struct GnssFix {
    uint32_t itow_ms{0};
    int32_t  lat_e7{0};     // Directly matches BNEAT-TLM v1 offset 24
    int32_t  lon_e7{0};     // Directly matches BNEAT-TLM v1 offset 28
    int32_t  hmsl_mm{0};
    uint8_t  fix_type{0};   // 3 = 3D fix
    uint8_t  num_sv{0};
    bool     valid_3d{false};
};

class UbxMaxM10S {
public:
    static constexpr uint8_t  SYNC1        = 0xB5;
    static constexpr uint8_t  SYNC2        = 0x62;
    static constexpr uint8_t  CLS_NAV      = 0x01;
    static constexpr uint8_t  ID_NAV_PVT   = 0x07;
    static constexpr uint16_t NAV_PVT_LEN  = 92;

    // Feed UART DMA ring-buffer bytes one at a time; returns true on verified NAV-PVT fix
    bool feed(uint8_t b) noexcept {
        switch (st_) {
            case State::S1: if (b == SYNC1) st_ = State::S2; return false;
            case State::S2: st_ = (b == SYNC2) ? State::CLS : State::S1; return false;
            case State::CLS:
                cls_ = b; ck_a_ = b; ck_b_ = b; st_ = State::ID; return false;
            case State::ID:
                id_ = b; add_ck(b); st_ = State::LEN_L; return false;
            case State::LEN_L:
                len_ = b; add_ck(b); st_ = State::LEN_H; return false;
            case State::LEN_H:
                len_ |= static_cast<uint16_t>(b) << 8;
                add_ck(b);
                idx_ = 0;
                st_ = (len_ == NAV_PVT_LEN && cls_ == CLS_NAV && id_ == ID_NAV_PVT)
                    ? State::PAYLOAD : State::S1;
                return false;
            case State::PAYLOAD:
                payload_[idx_++] = b;
                add_ck(b);
                if (idx_ >= NAV_PVT_LEN) st_ = State::CK_A;
                return false;
            case State::CK_A:
                st_ = (b == ck_a_) ? State::CK_B : State::S1;
                return false;
            case State::CK_B:
                st_ = State::S1;
                if (b != ck_b_) return false;
                parse_nav_pvt();
                return true;
        }
        return false;
    }

    const GnssFix& fix() const noexcept { return fix_; }

private:
    enum class State : uint8_t { S1, S2, CLS, ID, LEN_L, LEN_H, PAYLOAD, CK_A, CK_B };

    void add_ck(uint8_t b) noexcept {
        ck_a_ = static_cast<uint8_t>(ck_a_ + b);
        ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
    }

    template <typename T>
    T le(size_t off) const noexcept {
        T v{};
        std::memcpy(&v, payload_.data() + off, sizeof(T));
        return v;
    }

    void parse_nav_pvt() noexcept {
        fix_.itow_ms  = le<uint32_t>(0);
        fix_.fix_type = payload_[20];
        fix_.num_sv   = payload_[23];
        fix_.lon_e7   = le<int32_t>(24);
        fix_.lat_e7   = le<int32_t>(28);
        fix_.hmsl_mm  = le<int32_t>(36);
        fix_.valid_3d = (fix_.fix_type >= 3U) && (fix_.num_sv >= 4U);
    }

    State st_{State::S1};
    uint8_t cls_{0}, id_{0}, ck_a_{0}, ck_b_{0};
    uint16_t len_{0}, idx_{0};
    std::array<uint8_t, NAV_PVT_LEN> payload_{};
    GnssFix fix_{};
};

} // namespace bneat::drivers
