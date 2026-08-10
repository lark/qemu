





static inline unsigned granule_shift(uint32_t granule)
{
    unsigned shift = 0;

    while ((1u << shift) < granule) {
        shift++;
    }
    return shift;
}











