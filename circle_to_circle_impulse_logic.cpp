#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>

// Simple 2D Vector structure
struct Vec2 {
    float x, y;
    Vec2 operator-(const Vec2& v) const { return {x - v.x, y - v.y}; }
    Vec2 operator+(const Vec2& v) const { return {x + v.x, y + v.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    void operator-=(const Vec2& v) { x -= v.x; y -= v.y; }
    void operator+=(const Vec2& v) { x += v.x; y += v.y; }
    
    float Length() const { return std::sqrt(x * x + y * y); }
    float Dot(const Vec2& v) const { return x * v.x + y * v.y; }
};

// The Physical Object (Body)
struct Body {
    Vec2 position;
    Vec2 velocity;
    float mass;
    float inv_mass; // Article suggests storing 1/mass for performance
    float restitution; // Bounciness (e)
    float radius;      // For Circle collisions

    Body(float m, float r, Vec2 pos) : mass(m), radius(r), position(pos) {
        if (m == 0) inv_mass = 0; // Infinite mass
        else inv_mass = 1.0f / m;
        velocity = {0, 0};
        restitution = 0.5f; // Default bounciness
    }
};

// The Manifold (Collision Data)
struct Manifold {
    Body *A;
    Body *B;
    float penetration;
    Vec2 normal;
};

// --- PHYSICS FUNCTIONS FROM THE ARTICLE ---

// Equation 10 Implementation: Resolve Impulse
void ResolveCollision(Manifold& m) {
    Body* A = m.A;
    Body* B = m.B;

    // 1. Calculate relative velocity (Equation 1)
    Vec2 rv = B->velocity - A->velocity;

    // 2. Calculate relative velocity in terms of the normal (Equation 2)
    float velAlongNormal = rv.Dot(m.normal);

    // Do not resolve if velocities are separating
    if (velAlongNormal > 0) return;

    // 3. Calculate restitution (e)
    float e = std::min(A->restitution, B->restitution);

    // 4. Calculate impulse scalar j (Equation 10)
    float j = -(1.0f + e) * velAlongNormal;
    j /= A->inv_mass + B->inv_mass;

    // 5. Apply impulse (Equation 8)
    Vec2 impulse = m.normal * j;
    A->velocity -= impulse * A->inv_mass;
    B->velocity += impulse * B->inv_mass;
}

// Correcting "Sinking" Objects (Linear Projection)
void PositionalCorrection(Manifold& m) {
    const float percent = 0.2f; // 20% to 80%
    const float slop = 0.01f;    // Allowed overlap
    Vec2 correction = m.normal * (std::max(m.penetration - slop, 0.0f) / (m.A->inv_mass + m.B->inv_mass)) * percent;
    m.A->position -= correction * m.A->inv_mass;
    m.B->position += correction * m.B->inv_mass;
}

// Circle vs Circle Collision Detection
bool CircleVsCircle(Manifold& m) {
    Vec2 n = m.B->position - m.A->position;
    float r = m.A->radius + m.B->radius;
    float dist = n.Length();

    if (dist > r) return false;

    if (dist != 0) {
        m.penetration = r - dist;
        m.normal = n * (1.0f / dist); // Normalized vector
        return true;
    } else {
        // Bodies are on the exact same position
        m.penetration = m.A->radius;
        m.normal = {1, 0};
        return true;
    }
}

int main() {
    // Create two test objects
    Body ballA(1.0f, 10.0f, {0, 0});
    ballA.velocity = {10, 0}; // Moving right

    Body ballB(1.0f, 10.0f, {15, 0});
    ballB.velocity = {-10, 0}; // Moving left

    std::cout << "Before: A_vel=" << ballA.velocity.x << " B_vel=" << ballB.velocity.x << "\n";

    // Detect and Resolve
    Manifold m;
    m.A = &ballA;
    m.B = &ballB;

    if (CircleVsCircle(m)) {
        ResolveCollision(m);
        PositionalCorrection(m);
    }

    std::cout << "After:  A_vel=" << ballA.velocity.x << " B_vel=" << ballB.velocity.x << "\n";

    return 0;
}