package first.robot.tools.math;

public class Vector {
    public double i;
    public double j;

    public Vector(double i, double j) {
        this.i = i;
        this.j = j;
    }

    public Vector add(Vector other) {
        return new Vector(this.i + other.i, this.j + other.j);
    }

    public Vector subtract(Vector other) {
        return new Vector(this.i - other.i, this.j - other.j);
    }

    public Vector reverse() {
        return new Vector(-this.i, -this.j);
    }

    public double dot(Vector other) {
        return this.i * other.i + this.j * other.j;
    }

    public double magnitude() {
        return Math.sqrt(i * i + j * j);
    }

    public Vector normalize() {
        double mag = magnitude();
        if (mag == 0)
            return new Vector(0, 0);
        return new Vector(i / mag, j / mag);
    }

    public Vector scale(double scalar) {
        return new Vector(i * scalar, j * scalar);
    }
}