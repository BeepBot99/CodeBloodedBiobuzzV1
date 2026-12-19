plugins {
    id("dev.frozenmilk.teamcode") version "12.0.0-1.2.3"
    id("dev.frozenmilk.sinister.sloth.load") version "0.3.2"
}

repositories {
    maven("https://jitpack.io/")
    maven("https://maven.anygeneric.dev/")

}

ftc {
    sdk.TeamCode()
    dairy {
        implementation(Sloth)
        implementation(slothboard)
    }
}

dependencies {
    implementation("com.pedropathing:revhub:3.0.2")
    implementation("com.pedropathing:tuning:1.0.3")
    implementation("com.pedropathing.ivy:pedro:1.1.1")
    implementation("dev.frozenmilk.dairy:CachingHardware:1.0.0")

    implementation("com.github.haifengl:smile-interpolation:2.6.0") {
        exclude(group = "org.slf4j")
    }
    implementation("dev.nextftc.v2:telemetry-ftc:0.4.0")
    implementation("com.davisluxenberg:Profiler:1.0.0")
    implementation("org.solverslib:photon:0.3.6")
    implementation("dev.anygeneric:blazeftc:0.1.67")
    implementation("dev.anygeneric:blazeftc_pedro3:0.1.67")

    testImplementation("org.codeblooded.ftcodesim:ftcodesim:0.3.1-beta")
    testImplementation("junit:junit:4.13.2")
    testImplementation("org.robolectric:robolectric:4.14.1")
}

// Robolectric 4.14.1's ASM version cannot instrument Java 25 class files.
// Keep the Android simulation tests on a compatible runtime without changing
// the Gradle daemon or Android build toolchain.
tasks.withType<Test>().configureEach {
    javaLauncher.set(javaToolchains.launcherFor {
        languageVersion.set(JavaLanguageVersion.of(21))
    })
}
