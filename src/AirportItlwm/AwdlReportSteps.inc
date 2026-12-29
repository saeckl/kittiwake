// SPDX-License-Identifier: GPL-2.0
// The steps of serviceReport and the record they share. Included into the class that owns
// the report: AirportItlwm, and the classes the host tests build in its place.

    /* One pass of serviceReport: what was read once and what the steps decide. */
    struct ReportPass {
        uint64_t edgeNs = 0;            // the timer edge this pass was woken for; 0: an ordinary pass
        bool interested = false;        // a follower report has business in this pass
        bool pending = false;           // a withdrawal is owed first
        bool rootInterested = false;    // the root's own report has business in this pass
        LifecycleAwdlInterface *retiredVif = nullptr; // an interface that was replaced while it held the report
        awdl_shadow::Payloads takeoverPayload{};      // the close of its covered window
        bool closeTakeover = false;     // that close is to be posted
        uint64_t deadline = 0;          // host time this service must run again at the latest
        bool recovering = false;        // the arm pauses after a lost root and waits for its successor
        bool resumeReady = false;       // and the arm could resume now
        LifecycleAwdlInterface *vif = nullptr; // the AWDL interface of this pass
        const void *manager = nullptr;  // its manager in the family; null: not up, stopping or unconfirmed
        const uint8_t *bytes = nullptr; // the same, to read its fields
        bool healthy = false;           // the private receive path stands
        uint32_t raw = 0, readUs = 0;   // the device clock, read once, and how long the read took
        uint64_t probe = 0, before = 0, afterRead = 0; // host times around that read
        bool clockOK = false;           // the read succeeded inside a session
        awdl_shadow::Payloads payload{}; // what the follower report posts
        unsigned message = 0;           // 41, 43 or 46; 0: nothing
        unsigned wakeUs = 0;            // come back after this long
        uint64_t openingWakeNs = 0;     // come back at this opening
        bool rootOpeningWake = false;   // that opening is the root's own window
        bool rootWindowOpen = false;    // the root's own window is open; the follower posts nothing
    };
    void sampleHeldTemplateWait();
    void preflightReport(awdl_peer::Input &p, ReportPass &pass);
    void closeRetiredReport(ReportPass &pass);
    void readReportInputs(ReportPass &pass);
    void armReportWakes(const ReportPass &pass);
    bool serviceRootReport(ReportPass &pass);
    void planFollowerReport(awdl_peer::Input &p, ReportPass &pass);

    /* One try of the follower's report to open a window: what the steps of
     * planFollowerReport find out on the way to message 41. */
    struct FollowerOpening {
        uint64_t now = 0;               // host time of this try
        bool relocking = false;         // a lost root is being waited for
        bool concurrent = false;        // channel 44 can be heard beside the station's channel
        uint64_t stamp = 0;             // the shadow's clock at this try
        bool haveStamp = false;         // that clock could be read
        bool following = false;         // the family already follows this root
        bool live = false;              // the family must really follow this parent through the close
        bool bootstrapLive = false;     // opened on the manager's own word, without a template
        const awdl_prediction::TemplateSummary *t = nullptr; // the family's election template
        uint32_t self = 0;              // the family's own metric
        bool currentTreeRecovery = false; // a first opening after a silent reset, on the same tree
        bool bootstrap41 = false;       // opens without an election; spends the allowance only when committed
        bool renewedBootstrap = false;  // and that allowance was renewed for it
        uint64_t dispatch = 0;          // host time the opening is committed at
        uint64_t dispatchBound = 0;     // microseconds past the true opening, at most
        bool audible = false;           // the root is heard
        bool staleOpening = false;      // an opening the family let go stale is opened again
    };
    void beginFollowerPlan(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool blockOpening(awdl_peer::Input &p, const FollowerOpening &attempt, unsigned gate);
    bool refuseOpening(awdl_peer::Input &p, const ReportPass &pass, const FollowerOpening &attempt,
                       awdl_shadow::ReportGate gate, uint32_t value = 0, unsigned detail = awdl_report::OpenGates::Count);
    bool roleWithdrawalSettled(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool reportStateAllowsOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool relockAllowsReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool switchAllowsReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool activeFollowerMayReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool passiveReportStands(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool closeOutstandingReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool openingGatesPass(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool electionAllowsOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool activeElectionAllows(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool passiveElectionAllows(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool dispatchOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    void commitOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt);
    bool postFollowerReport(ReportPass &pass);

    /* One withdrawal of the report: what withdrawReport and its steps decide. */
    struct ReportWithdrawal {
        LifecycleAwdlInterface *vif = nullptr; // the interface that holds the report
        bool silent = false;            // the report ends without a 46
        bool close = false;             // a silent end still owes the 43 of a covered window
        bool scanRetirement = false;    // withdrawn for a scan
        bool passiveRetirement = false; // a passive report is retired for an operator's arm
        awdl_shadow::Payloads payload{}; // the 43 of a silent end
        uint64_t graceWakeUs = 0;       // not 0: the grace for the station's return still runs
        bool current = false;           // the interface is the current one, up and confirmed
        const uint8_t *manager = nullptr; // its manager in the family; null: not current
        uint64_t now = 0;               // host time the withdrawal was settled at
        bool verifying = false;         // withdrawn to verify the root
        bool familySilent = false;      // withdrawn because the family did not answer
        bool rootRoleWithdrawal = false; // withdrawn because the family elected us; not a recovery
        bool ownCall = false;           // this call entered the family itself and leaves it
    };
    void graceBeforeWithdrawal(awdl_peer::Input &p, ReportWithdrawal &withdrawal);
    void settleWithdrawal(awdl_peer::Input &p, ReportWithdrawal &withdrawal);
    void retireReportSilently(awdl_peer::Input &p, ReportWithdrawal &withdrawal);
    void announceWithdrawal(awdl_peer::Input &p, ReportWithdrawal &withdrawal);
    void postSilentClose(ReportWithdrawal &withdrawal);
    void postWithdrawal(ReportWithdrawal &withdrawal);
    void releaseWithdrawnAttempt(awdl_peer::Input &p, ReportWithdrawal &withdrawal);
