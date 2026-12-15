#pragma once
#include <cmath>
#include <cstdint>

// Store tenths of a mile and prorate the oldest one as the window slides.
struct RollingFuelEconomy
{
  static constexpr uint32_t Format = 1;
  static constexpr unsigned SegmentCount = 100;
  static constexpr double SegmentMiles = 0.1;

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

  bool valid() const
  {
    if (format != Format || next >= SegmentCount || count > SegmentCount ||
        (count < SegmentCount && next != count) ||
        !std::isfinite(milesInSegment) || milesInSegment < 0.0f || milesInSegment >= SegmentMiles ||
        !std::isfinite(fuelInSegment) || fuelInSegment < 0.0f)
      return false;
    for (float fuel : gallons)
      if (!std::isfinite(fuel) || fuel < 0.0f)
        return false;
    return true;
  }
};
