// Compare the same solve with and without pressure on the contact stream.
template<class Fixture>
bool capacity(const std::string& name)
{
	const bool mixed=name=="capacity_mixed";
	Reporter limited(mixed?"capacity_order":name), reference(limited.trial.mode);
	reference.trial.third=limited.trial.third;
	reference.trial.extras=limited.trial.extras;
	reference.trial.previews=limited.trial.previews;
	CHECK(drive<Fixture>(limited,mixed) && drive<Fixture>(reference,mixed));
	CHECK(limited.finalV==reference.finalV && limited.finalX==reference.finalX);
	CHECK(limited.triggerCount==reference.triggerCount && limited.breaks==reference.breaks &&
		limited.advanceX==reference.advanceX && !limited.stats.empty());
	const auto& last=limited.stats.back();
	std::cout<<name<<" "<<limited.dump()<<" capacity="<<last.m_capacityBytes<<" used="<<last.m_usedBytes
		<<" dropped="<<last.m_droppedPairs<<" missing_extra="<<last.m_droppedExtraData<<'\n';
	for (const auto& state:limited.stats)
	{
		CHECK(state.m_usedBytes<=state.m_capacityBytes);
		if (limited.trial.locked) CHECK(!state.m_growthCount && state.m_capacityBytes==limited.trial.bytes);
	}
	if (name=="capacity_recovery")
	{
		CHECK(limited.order=="|C|" && limited.stats[0].m_invalidActorPairs==1 &&
			!last.overflowed() && last.m_usedBytes==144 && limited.batches[0].flags=="L.");
		return true;
	}
	if (name=="capacity_order" || mixed)
		CHECK(limited.order=="ABTW|" && limited.breaks==1 && limited.triggerCount==1 && limited.legacy=="T");
	if (name=="capacity_timing") CHECK(limited.order=="ABTCW|" && limited.legacy.size()==2);
	if (name=="capacity_preview_ccd" || name=="capacity_preview_frame")
		CHECK(limited.order=="ACW|" && near(limited.advanceX,limited.finalX-(name=="capacity_preview_frame"?btScalar(.1):0)));
	if (name=="capacity_preview_drop") CHECK(limited.order=="AW|" && near(limited.advanceX,limited.finalX));
	const bool none=name.find("short")!=std::string::npos || name.find("drop")!=std::string::npos ||
		name=="capacity_order" || name=="capacity_repeat" || mixed;
	if (none)
	{
		CHECK(limited.batches.empty() && limited.legacy.find('C')==std::string::npos);
		CHECK(!last.m_usedBytes && last.m_invalidActorPairs==1 && last.m_droppedPairs==1 && last.overflowed());
		return true;
	}
	CHECK(!limited.batches.empty());
	if (name=="capacity_partial")
	{
		CHECK(limited.partial==1 && limited.batches[0].flags=="F.F." && limited.legacy=="CC");
		CHECK(last.m_usedBytes==320 && last.m_droppedPairs==1 && last.m_incompleteActorPairs==1);
	}
	else if (name=="capacity_independent")
		CHECK(limited.batches.size()==1 && limited.legacy=="C" && last.m_invalidActorPairs==1 && last.m_droppedPairs==1);
	else if (name=="capacity_triple" || name=="capacity_triple_tight")
	{
		CHECK(limited.partial==1 && limited.legacy=="CCC" && limited.batches.size()==2 && last.m_usedBytes==640);
		CHECK(!last.m_droppedPairs && last.m_incompleteActorPairs==1 && last.m_droppedExtraData==1);
	}
	else
	{
		CHECK(!last.overflowed() && limited.order==reference.order && limited.legacy==reference.legacy);
		if (name=="capacity_grow") CHECK(last.m_growthCount==9 && last.m_capacityBytes==512 && last.m_usedBytes==320);
		if (name=="capacity_triple_grow") CHECK(last.m_usedBytes==1136 && last.m_capacityBytes==1280);
		if (name=="capacity_extend") CHECK(last.m_usedBytes==464 && limited.batches[0].flags=="F.F.F.");
		if (name=="capacity_persist") CHECK(last.m_usedBytes==248 && limited.stats[0].m_usedBytes==320);
		if (name=="capacity_removed" || name=="capacity_lost") CHECK(last.m_usedBytes==72);
		if (name=="capacity_handover") CHECK(last.m_usedBytes==320);
		if (name.find("_fit")!=std::string::npos || name=="capacity_velocities" || name=="capacity_both")
			CHECK(last.m_usedBytes==limited.trial.bytes);
	}
	return true;
}

template<class Fixture>
bool capacityControl(const std::string& name)
{
	Fixture fixture;
	auto& w=fixture.world;
	auto& r=w.getContactRouting();
	btPhysXContactSceneParameters p;
	CHECK(!r.getContactReportStreamBufferSize() && !r.flushContactReportStream().isOk());
	CHECK(p.m_contactReportStreamBufferSize==8192 && !p.m_disableContactReportBufferResize);
	p.m_contactReportStreamBufferSize=0;
	CHECK(!r.setSceneContactGeneration(true,p).isOk());
	const bool stress=name=="capacity_mass" || name=="capacity_mass_grow";
	p.m_contactReportStreamBufferSize=stress?8192:1;
	p.m_disableContactReportBufferResize=name=="capacity_mass";
	CHECK(enableCcd(w,p));
	++p.m_contactReportStreamBufferSize;
	CHECK(!r.setSceneContactGeneration(true,p).isOk());
	--p.m_contactReportStreamBufferSize;
	p.m_disableContactReportBufferResize=!p.m_disableContactReportBufferResize;
	CHECK(!r.setSceneContactGeneration(true,p).isOk());
	Reporter log("nonsolving");
	log.route=&r;
	r.setSceneCallbacks(&log);
	btSphereShape shape(btScalar(.2));
	std::vector<std::unique_ptr<Body> > actors;
	const int count=stress?128:1;
	for (int i=0;i<count;++i)
	{
		const btVector3 x=Y*btScalar(i+1);
		actors.emplace_back(new Body(w,shape,1,x-X*btScalar(.39)));
		actors.emplace_back(new Body(w,shape,0,x));
	}
	log.moving=actors[0].get();
	CHECK(w.stepSimulation(dt,0)==1 && r.getStatus().isOk() && log.ok);
	auto stats=r.getContactReportBufferStats();
	CHECK(r.getContactReportStreamBufferSize()==p.m_contactReportStreamBufferSize);
	const int accepted=name=="capacity_mass"?25:count;
	CHECK(stats.m_usedBytes==320u*accepted && stats.m_droppedPairs==unsigned(count-accepted));
	CHECK(r.getSceneEvents().size()==accepted && r.getSceneContactReports().size()==accepted && log.batches.size()==size_t(accepted));
	if (name=="capacity_mass_grow") CHECK(stats.m_growthCount==3 && stats.m_capacityBytes==65536);
	if (stress) return true;
	CHECK(stats.m_capacityBytes==512 && w.stepSimulation(0,1,dt)==0);
	CHECK(!r.getSceneEvents().size() && !r.getContactReportBufferStats().m_usedBytes && r.getContactReportBufferStats().m_capacityBytes==512);
	CHECK(w.stepSimulation(dt,0)==1 && r.getContactReportBufferStats().m_usedBytes==248 && !r.getContactReportBufferStats().m_growthCount);
	CHECK(r.flushContactReportStream().isOk() && r.getContactReportBufferStats().m_capacityBytes==1 &&
		!r.getSceneContactReports().size() && !r.getSceneEvents().size());
	CHECK(w.stepSimulation(dt,0)==1 && r.getContactReportBufferStats().m_usedBytes==248 &&
		r.getContactReportBufferStats().m_capacityBytes==256 && log.batches.back().flags=="P.");
	return true;
}
