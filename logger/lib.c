/* Minimal freestanding libc replacements for the logger firmware. */

int strncmp(const char *a, const char *b, unsigned long n)
{
    unsigned long i;
    for (i = 0; i < n; i++) {
        if (a[i] != b[i]) return (unsigned char)a[i] - (unsigned char)b[i];
        if (a[i] == 0) return 0;
    }
    return 0;
}

void *memset(void *s, int c, unsigned long n)
{
    unsigned char *p = (unsigned char *)s;
    while (n--) *p++ = (unsigned char)c;
    return s;
}

int atoi(const char *s)
{
    int v = 0, sign = 1;
    while (*s == ' ' || *s == '\t') s++;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') s++;
    while (*s >= '0' && *s <= '9') v = v * 10 + (*s++ - '0');
    return v * sign;
}

double atof(const char *s)
{
    double v = 0.0, frac = 0.1;
    int sign = 1, seen = 0;
    while (*s == ' ' || *s == '\t') s++;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') s++;
    while ((*s >= '0' && *s <= '9') || (*s == '.' && !seen)) {
        if (*s == '.') { seen = 1; s++; continue; }
        if (!seen) v = v * 10.0 + (*s - '0');
        else { v += (*s - '0') * frac; frac *= 0.1; }
        s++;
    }
    return sign * v;
}
