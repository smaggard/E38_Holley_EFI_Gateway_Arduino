#pragma once
#include <cmath>
#include <cstdint>

// Store 100 three-mile segments and prorate the oldest one as the window slides.
struct RollingFuelEconomy
{
  static constexpr uint32_t Format = 2;
  static constexpr double MinimumMiles = 5.0;
  static constexpr unsigned SegmentCount = 100;
  static constexpr double SegmentMiles = 3.0;

  uint32_t format = Format;
  unsigned next = 0;
  unsigned count = 0;
  double milesInSegment = 0;
  double fuelInSegment = 0;
  float gallons[SegmentCount]{};

  void add(double miles, double fuel)
  {
    // Fuel used at idle belongs to the current segment without adding miles.
    while (miles > 0.0 && milesInSegment + miles >= SegmentMiles)
    {
      const double remaining = std::fmin(miles, SegmentMiles - milesInSegment);
      const double fuelToBoundary = fuel * (remaining / miles);
      gallons[next] = fuelInSegment + fuelToBoundary;
      next = (next + 1) % SegmentCount;
      if (count < SegmentCount)
        ++count;
      miles -= remaining;
      fuel -= fuelToBoundary;
      milesInSegment = 0;
      fuelInSegment = 0;
    }
    milesInSegment += miles;
    fuelInSegment += fuel;
  }

  void totals(double &miles, double &fuel) const
  {
    miles = count * SegmentMiles + milesInSegment;
    fuel = fuelInSegment;
    for (unsigned i = 0; i < count; ++i)
      fuel += gallons[i];
    if (count == SegmentCount)
    {
      miles = SegmentCount * SegmentMiles;
      fuel -= gallons[next] * (milesInSegment / SegmentMiles);
    }
  }

  bool restore(const RollingFuelEconomy &saved)
  {
    constexpr uint32_t legacyFormat = 1;
    constexpr double legacySegmentMiles = 0.1;
    if (saved.format == Format && saved.valid(SegmentMiles))
    {
      *this = saved;
      return true;
    }
    if (saved.format != legacyFormat || !saved.valid(legacySegmentMiles))
      return false;

    // Format 1 used the same flash layout with tenth-mile segments.
    const unsigned oldest = saved.count == SegmentCount ? saved.next : 0;
    for (unsigned i = 0; i < saved.count; ++i)
    {
      const unsigned index = (oldest + i) % SegmentCount;
      const double miles = i == 0 && saved.count == SegmentCount
                             ? legacySegmentMiles - saved.milesInSegment : legacySegmentMiles;
      add(miles, saved.gallons[index] * (miles / legacySegmentMiles));
    }
    add(saved.milesInSegment, saved.fuelInSegment);
    return true;
  }

private:
  bool valid(double segmentMiles) const
  {
    if (next >= SegmentCount || count > SegmentCount ||
        (count < SegmentCount && next != count) ||
        !std::isfinite(milesInSegment) || milesInSegment < 0.0f || milesInSegment >= segmentMiles ||
        !std::isfinite(fuelInSegment) || fuelInSegment < 0.0f)
      return false;
    for (float fuel : gallons)
      if (!std::isfinite(fuel) || fuel < 0.0f)
        return false;
    return true;
  }
};
