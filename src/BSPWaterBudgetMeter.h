#if !defined(BSP_WATER_BUDGET_METER_H)
#    define BSP_WATER_BUDGET_METER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterVolume.h"

#    include <algorithm>
#    include <cstddef>
#    include <cstdint>

//Counts what one step of the water volume generator spends against its BSPWaterBudget.
namespace GoldSrcAssetConverter
{
//The work and the held vertices of one step, as BSPWaterBudget counts them. The step checks each spending as it makes
//it, before the next, and abandons its result when one exceeds the budget.
class CWaterBudgetMeter
{
public:
    explicit CWaterBudgetMeter(const BSPWaterBudget& budget) :
        m_Budget(budget)
    {
    }

    //Spends work; false when the work spent exceeds the budget.
    bool SpendWork(std::uint64_t work)
    {
        m_Work += work;

        return m_Work <= m_Budget.maxWork;
    }

    //Holds vertices; false when the vertices held exceed the budget.
    bool HoldVertices(std::size_t count)
    {
        m_HeldVertices += count;
        m_PeakHeldVertices = std::max(m_PeakHeldVertices, m_HeldVertices);

        return m_HeldVertices <= m_Budget.maxHeldVertices;
    }

    //Releases vertices held before.
    void ReleaseVertices(std::size_t count)
    {
        m_HeldVertices -= count;
    }

    std::uint64_t GetWork() const
    {
        return m_Work;
    }

    std::size_t GetPeakHeldVertices() const
    {
        return m_PeakHeldVertices;
    }

private:
    const BSPWaterBudget m_Budget;

    std::uint64_t m_Work{};
    std::size_t   m_HeldVertices{};
    std::size_t   m_PeakHeldVertices{};
};
} // namespace GoldSrcAssetConverter

#endif
