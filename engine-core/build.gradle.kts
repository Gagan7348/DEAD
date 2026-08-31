plugins {
    kotlin("jvm")
    application
}

application {
    mainClass.set("ps168.engine.cli.EngineRunner")
}

dependencies {
    // Standard Kotlin library
    implementation(kotlin("stdlib"))
    
    // For parsing CSVs in the evaluation runner (e.g. Kotlin CSV, or just use core)
    // Core math can use commons-math for matrix operations if needed, but the prompt
    // implies building custom EKF math or using simple primitives. Let's add commons-math
    // just in case we need complex matrix inversions for the EKF.
    implementation("org.apache.commons:commons-math3:3.6.1")
    
    // ONNX Runtime for ML Velocity Model (Rung 4)
    implementation("com.microsoft.onnxruntime:onnxruntime:1.19.0")
    
    // Testing
    testImplementation(kotlin("test"))
}

kotlin {
    jvmToolchain(17)
}
